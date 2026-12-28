// LIFT / Coach — Seeed Studio XIAO ESP32-C3
// Board: XIAO_ESP32C3. Sensor libraries: Adafruit LIS3DH + VL53L0X.
#include <Arduino.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <LittleFS.h>
#include <Adafruit_LIS3DH.h>
#include <Adafruit_Sensor.h>
#include <Adafruit_VL53L0X.h>
#include <math.h>

#include <stdint.h>
#include <math.h>
// Pure state machine: works independently of Arduino for host-side tests.
struct Rep { uint32_t ms; int rom; };
class RepEngine {
public:
  static const int MAX_REPS=120;
  Rep reps[MAX_REPS]; int count=0; int minTravel=150; float baseline=0;
  bool moving=false, qualified=false; int direction=0; float peak=0;
  uint32_t onset=0, returnedAt=0, lastValid=0; bool returning=false, needsHome=false, haveValid=false;
  void reset(float start,int minimum) { count=0; baseline=start; minTravel=minimum; cancel(); needsHome=false; haveValid=false; }
  void cancel(){ moving=false; qualified=false; direction=0; peak=0; returning=false; }
  void invalid(uint32_t now){ if(haveValid && now-lastValid>350){cancel();needsHome=true;} }
  bool update(float distance,uint32_t now){
    if(count>=MAX_REPS) return false;
    if(haveValid && now-lastValid>350){cancel();needsHome=true;}
    lastValid=now;haveValid=true;
    const float delta=distance-baseline, departure=fmaxf(25.0f,minTravel*.30f), home=fmaxf(15.0f,minTravel*.18f);
    if(needsHome){if(fabsf(delta)<=home)needsHome=false;return false;}
    if(!moving){if(fabsf(delta)>=departure){moving=true;direction=delta>0?1:-1;onset=now;peak=fabsf(delta);}return false;}
    float travel=direction*delta;
    if(now-onset>30000 || travel < -departure){cancel();needsHome=true;return false;}
    if(travel>peak)peak=travel;
    if(peak>=minTravel)qualified=true;
    if(fabsf(delta)<=home){
      if(!returning){returning=true;returnedAt=now;}
      if(now-returnedAt>=100){
        bool success=qualified && returnedAt-onset>=300;
        if(success)reps[count++]={returnedAt-onset,(int)lroundf(peak)};
        cancel();return success;
      }
    }else returning=false;
    return false;
  }
};

// Dashboard is stored in data/dashboard.html and served from LittleFS.

constexpr int MOTOR_PIN=D1;
constexpr int SDA_PIN=D4, SCL_PIN=D5;
constexpr uint8_t ACCEL_ADDR=0x18;
const char* SSID="LIFT-Coach";
const char* WIFI_PASSWORD="liftcoach"; // Wi-Fi password only, not a user login.
constexpr float MAX_TILT=10.0f;
constexpr uint32_t MOTOR_PULSE_MS=300, MOTOR_COOLDOWN_MS=650, ACCEL_SAMPLE_MS=10;
constexpr int MIN_DISTANCE=30, MAX_DISTANCE=2000;
constexpr uint32_t SAMPLE_MS=10, CAL_MS=1800, CAL_TIMEOUT=15000;
Adafruit_LIS3DH lis;
Adafruit_VL53L0X tof;
WebServer server(80);
RepEngine engine;
enum Phase { IDLE, CALIBRATING, ACTIVE, FINISHED };
Phase phase=IDLE;
bool accelOK=false,tofOK=false,feedback=true,orientationValid=false,orientationKnown=false;
bool motorOn=false, distanceValid=false, accelValid=false, filterReady=false;
uint32_t motorStarted=0,lastMotor=0,lastSample=0,calStarted=0,stableSince=0,started=0,finishedElapsed=0;
int minimumTravel=150, samples=0, rawDistance=0;
float rx=0,ry=0,rz=0, gx=0,gy=0,gz=0, sumX=0,sumY=0,sumZ=0,sumDist=0,calFirstDist=0;
float referenceMagnitude=9.81f,filteredDistance=0,tilt=0,accelDeviation=0;
float ax=0,ay=0,az=0,mag=0,peakAccel=0, speed=0,previousDistance=0, speedLimit=60;
uint32_t lastAccel=0,lastRange=0,previousRange=0,motorPulses=0;
int rangeStatus=-1,fastSamples=0; bool speedValid=false,havePreviousRange=false;
const char* lastTrigger="None";
const char* message="Ready. Start at one end of the lift.";

float magnitude(float x,float y,float z){return sqrtf(x*x+y*y+z*z);}
void stopMotor(){digitalWrite(MOTOR_PIN,LOW);motorOn=false;}
void pulseMotor(uint32_t now,const char* reason){if(!motorOn){digitalWrite(MOTOR_PIN,HIGH);motorOn=true;motorStarted=now;lastMotor=now;motorPulses++;lastTrigger=reason;}}
void serviceMotor(uint32_t now){if(motorOn&&now-motorStarted>=MOTOR_PULSE_MS)stopMotor();}
void clearCalibration(){samples=0;sumX=sumY=sumZ=sumDist=0;stableSince=0;}
const char* phaseName(){switch(phase){case CALIBRATING:return "calibrating";case ACTIVE:return "active";case FINISHED:return "finished";default:return "idle";}}
uint32_t elapsed(){return phase==ACTIVE?millis()-started:phase==FINISHED?finishedElapsed:0;}
void finishSet(){finishedElapsed=elapsed();phase=FINISHED;speedValid=false;engine.cancel();stopMotor();message="Set complete. Export your results or start a new exercise.";}

// Stability is a descriptive prototype metric, not a technique/safety grade.
// Project acceleration perpendicular to the stationary calibration vector.
struct StabilityResult { float rms=0, peak=0, coverage=0; int score=-1; };
struct StabilityTracker {
  float sumSquares=0, peak=0; uint32_t validMs=0, last=0; unsigned samples=0;
  void reset(uint32_t now){sumSquares=peak=0;validMs=0;last=now;samples=0;}
  void sample(uint32_t now,bool valid,float lateral){
    uint32_t dt=now-last;last=now;
    if(!valid||!isfinite(lateral)||dt==0||dt>25)return;
    sumSquares+=lateral*lateral*dt;validMs+=dt;peak=fmaxf(peak,lateral);samples++;
  }
  StabilityResult result(uint32_t duration) const {
    StabilityResult r;
    r.coverage=duration?fminf(100.0f,100.0f*validMs/duration):0;
    if(samples<15||r.coverage<60||!validMs)return r;
    r.rms=sqrtf(sumSquares/validMs);r.peak=peak;
    r.score=(int)lroundf(fmaxf(0.0f,100.0f-25.0f*r.rms));return r;
  }
};
float lateralMagnitude(float x,float y,float z,float bx,float by,float bz){
  float n=magnitude(bx,by,bz);if(n<0.5f)return NAN;
  float ux=bx/n,uy=by/n,uz=bz/n;
  float dot=x*ux+y*uy+z*uz;
  return magnitude(x-dot*ux,y-dot*uy,z-dot*uz);
}
StabilityTracker stability;
StabilityResult repStability[RepEngine::MAX_REPS];
float lateral=0;bool lateralValid=false;
// Accelerometer measures orientation and lateral acceleration; never triggers haptics.
void sampleAccel(uint32_t now){
  accelValid=false;lateralValid=false;
  if(accelOK){sensors_event_t e;if(lis.getEvent(&e)){ax=e.acceleration.x;ay=e.acceleration.y;az=e.acceleration.z;mag=magnitude(ax,ay,az);accelValid=isfinite(mag)&&mag>0.5f;}}
  if(!orientationKnown||!accelValid){orientationValid=false;if(phase==ACTIVE&&engine.moving)stability.sample(now,false,0);return;}
  float normDeviation=fabsf(mag-referenceMagnitude);
  // Ignore samples during motor vibration and its short settling period.
  if(motorOn|| (motorPulses && now-lastMotor<MOTOR_PULSE_MS+150)){if(phase==ACTIVE&&engine.moving)stability.sample(now,false,0);return;}
  // Compare against the prior gravity estimate before updating it.
  accelDeviation=magnitude(ax-gx,ay-gy,az-gz);
  float den=referenceMagnitude*magnitude(gx,gy,gz);
  float cosine=den>0.01f?(rx*gx+ry*gy+rz*gz)/den:0;
  tilt=acosf(fmaxf(-1,fminf(1,cosine)))*180.0f/PI;
  orientationValid=tilt<=MAX_TILT;
  if(phase==ACTIVE){
    peakAccel=fmaxf(peakAccel,accelDeviation);
    // Fixed reference prevents the gravity low-pass filter from absorbing lateral motion.
    lateral=lateralMagnitude(ax,ay,az,rx,ry,rz);
    lateralValid=orientationValid&&isfinite(lateral);
    if(engine.moving)stability.sample(now,lateralValid&&distanceValid&&!engine.returning,lateral);
  }
  if(normDeviation<1.5f){gx=.94f*gx+.06f*ax;gy=.94f*gy+.06f*ay;gz=.94f*gz+.06f*az;}
}
void sampleSensors(uint32_t now){
  if(!tofOK||!tof.isRangeComplete()){
    if(now-lastRange>350){rangeStatus=-1;distanceValid=false;speedValid=false;havePreviousRange=false;fastSamples=0;
      if(phase==ACTIVE){engine.invalid(now);filterReady=false;message="Distance sensor waiting for a valid reading.";}
      if(phase==CALIBRATING){clearCalibration();if(now-calStarted>CAL_TIMEOUT){phase=IDLE;message="Calibration timed out. Check the distance sensor.";}}
    }
    return;
  }
  rawDistance=tof.readRangeResult();rangeStatus=tof.readRangeStatus();now=millis();lastRange=now;
  distanceValid=rangeStatus==0&&rawDistance>=MIN_DISTANCE&&rawDistance<=MAX_DISTANCE;
  // Signed distance changes are converted to absolute sensor-axis speed (cm/s).
  if(phase==ACTIVE && distanceValid && orientationValid){
    if(havePreviousRange && now-previousRange>=20 && now-previousRange<=200){
      float instantaneous=fabsf(rawDistance-previousDistance)*100.0f/(now-previousRange);
      if(instantaneous<=300){speed=speedValid?.45f*speed+.55f*instantaneous:instantaneous;speedValid=true;
        if(speed>speedLimit)fastSamples++;else fastSamples=0;
        if(feedback && fastSamples>=2 && !motorOn && (!motorPulses||now-lastMotor>=MOTOR_COOLDOWN_MS)){pulseMotor(now,"Movement speed");fastSamples=0;}
      }else{speedValid=false;fastSamples=0;}
    }else{speedValid=false;fastSamples=0;}
    previousDistance=rawDistance;previousRange=now;havePreviousRange=true;
  }else{speedValid=false;havePreviousRange=false;fastSamples=0;}
  if(!accelOK||!tofOK){message="Sensor not detected. Check I2C wiring and restart.";return;}
  if(phase==CALIBRATING){
    if(now-calStarted>CAL_TIMEOUT){phase=IDLE;message="Calibration timed out. Hold still and aim the sensor at a valid target, then try again.";clearCalibration();return;}
    if(!accelValid||!distanceValid||fabsf(mag-9.81f)>1.5f){clearCalibration();message="Hold still with a clear distance reading to calibrate.";return;}
    if(samples && (fabsf(rawDistance-calFirstDist)>25||magnitude(ax-sumX/samples,ay-sumY/samples,az-sumZ/samples)>0.9f))clearCalibration();
    if(!samples){stableSince=now;calFirstDist=rawDistance;}
    ++samples;sumX+=ax;sumY+=ay;sumZ+=az;sumDist+=rawDistance;
    message="Calibrating. Keep the bar still at the starting position.";
    if(now-stableSince>=CAL_MS&&samples>=12){
      rx=sumX/samples;ry=sumY/samples;rz=sumZ/samples;referenceMagnitude=magnitude(rx,ry,rz);
      gx=rx;gy=ry;gz=rz;orientationKnown=true;orientationValid=true;tilt=0;accelDeviation=0;
      filteredDistance=sumDist/samples;filterReady=true;engine.reset(filteredDistance,minimumTravel);
      started=now;phase=ACTIVE;message="Ready. Move away from the start and return for one rep.";
    }return;
  }
  if(phase!=ACTIVE)return;
  // Count reps using valid distance readings even when orientation is tilted.
  // Speed feedback and stability retain their separate orientation checks.
  if(!distanceValid){
    engine.invalid(now);filterReady=false;
    message="Distance invalid. Aim at a clear target in range.";return;
  }
  if(!filterReady){filteredDistance=rawDistance;filterReady=true;}else filteredDistance=.55f*filteredDistance+.45f*rawDistance;
  bool wasMoving=engine.moving;
  uint32_t oldOnset=engine.onset;
  bool counted=engine.update(filteredDistance,now);
  if(counted){int i=engine.count-1;repStability[i]=stability.result(engine.reps[i].ms);}
  if(engine.moving&&(!wasMoving||engine.onset!=oldOnset))stability.reset(now);
  else if(!engine.moving)stability.reset(now);
  if(engine.count>=RepEngine::MAX_REPS){finishSet();message="Rep limit reached. Set saved in device memory; export now.";return;}
  if(!accelValid||!orientationValid){
    message=counted?"Rep recorded; orientation uncertain. Travel may be inaccurate.":!accelValid?"Accelerometer unavailable; counting with valid distance only.":"Tilted: rep counting continues. Travel may be inaccurate; speed feedback paused.";
  }else{
    message=counted?"Rep recorded. Ready for the next rep.":engine.needsHome?"Return to the starting position before beginning a new rep.":engine.moving?(engine.qualified?"Return to the starting position.":"Continue the movement."):"Ready for the next rep.";
  }
}

void sendState(){
  String j; j.reserve(720+engine.count*115);
  j="{\"phase\":\"";j+=phaseName();j+="\",\"message\":\"";j+=message;j+="\",\"elapsed\":";j+=elapsed();
  j+=",\"orientation\":\"";j+=!orientationKnown?"uncalibrated":!accelValid?"unavailable":orientationValid?"valid":"tilted";j+="\"";
  j+=",\"distance\":";if(distanceValid)j+=rawDistance;else j+="null";
  j+=",\"tilt\":";if(orientationKnown&&accelValid)j+=String(tilt,1);else j+="null";
  j+=",\"accel\":";if(orientationKnown&&accelValid)j+=String(accelDeviation,2);else j+="null";
  j+=",\"accelOK\":";j+=accelOK?"true":"false";j+=",\"tofOK\":";j+=tofOK?"true":"false";
  j+=",\"rawDistance\":";if(rangeStatus>=0)j+=rawDistance;else j+="null";
  j+=",\"rangeStatus\":";j+=rangeStatus;
  j+=",\"speed\":";if(speedValid)j+=String(speed,1);else j+="null";
  j+=",\"peakAccel\":";j+=String(peakAccel,2);
  j+=",\"lateral\":";if(lateralValid&&phase==ACTIVE)j+=String(lateral,2);else j+="null";
  j+=",\"motorPulses\":";j+=motorPulses;
  j+=",\"lastTrigger\":\"";j+=lastTrigger;j+="\"";
  j+=",\"speedLimit\":";j+=String(speedLimit,0);
  j+=",\"minrom\":";j+=minimumTravel;j+=",\"feedback\":";j+=feedback?"true":"false";j+=",\"reps\":[";
  for(int i=0;i<engine.count;i++){if(i)j+=',';j+="{\"ms\":";j+=engine.reps[i].ms;j+=",\"rom\":";j+=engine.reps[i].rom;
    const StabilityResult &r=repStability[i];
    j+=",\"stability\":";if(r.score>=0)j+=r.score;else j+="null";
    j+=",\"lateralRms\":";if(r.score>=0)j+=String(r.rms,3);else j+="null";
    j+=",\"lateralPeak\":";if(r.score>=0)j+=String(r.peak,3);else j+="null";
    j+=",\"coverage\":";j+=String(r.coverage,0);j+='}';}j+="]}";
  server.sendHeader("Cache-Control","no-store");server.send(200,"application/json",j);
}
void handleStart(){
  if(phase==ACTIVE||phase==CALIBRATING){server.send(409,"text/plain","Finish the current exercise first.");return;}
  if(!accelOK||!tofOK){server.send(503,"text/plain","Sensor missing. Check wiring and restart.");return;}
  int rom=server.arg("rom").toInt();if(rom<50||rom>800){server.send(400,"text/plain","Minimum travel must be 5 to 80 cm.");return;}
  int requestedSpeed=server.hasArg("speed")?server.arg("speed").toInt():60;
  if(requestedSpeed<15||requestedSpeed>200){server.send(400,"text/plain","Speed limit must be 15 to 200 cm/s.");return;}
  speedLimit=requestedSpeed;stability.reset(millis());lateralValid=false;motorPulses=0;lastTrigger="None";peakAccel=0;speedValid=false;havePreviousRange=false;fastSamples=0;
  minimumTravel=rom;feedback=server.arg("feedback")!="0";engine.reset(0,rom);finishedElapsed=0;orientationKnown=false;orientationValid=false;filterReady=false;stopMotor();clearCalibration();calStarted=millis();phase=CALIBRATING;message="Hold still while calibrating.";sendState();
}
void setup(){
  pinMode(MOTOR_PIN,OUTPUT);stopMotor();Serial.begin(115200);Wire.begin(SDA_PIN,SCL_PIN);
  accelOK=lis.begin(ACCEL_ADDR);if(accelOK){lis.setRange(LIS3DH_RANGE_4_G);lis.setDataRate(LIS3DH_DATARATE_100_HZ);}
  tofOK=tof.begin(0x29,false,&Wire,Adafruit_VL53L0X::VL53L0X_SENSE_LONG_RANGE);
  if(tofOK){tofOK=tof.startRangeContinuous(60);lastRange=millis();}Serial.printf("LIS3DH: %s | VL53L0X: %s\n",accelOK?"OK":"FAILED",tofOK?"OK":"FAILED");
  if(!accelOK||!tofOK)message="Sensor not detected. Check I2C wiring and restart.";
  WiFi.mode(WIFI_AP);if(!WiFi.softAP(SSID,WIFI_PASSWORD)){Serial.println("Wi-Fi AP failed. Restart board.");return;}
  Serial.print("Join LIFT-Coach, then open http://");Serial.println(WiFi.softAPIP());
  // Mount the uploaded file system without automatically erasing its contents.
  if (!LittleFS.begin(false)) {
    Serial.println("LittleFS not mounted. Upload the file system image.");
  }

  server.on("/", HTTP_GET, [] {
    File page = LittleFS.open("/dashboard.html", "r");
    if (!page) {
      server.send(503, "text/plain",
                  "Dashboard missing. Upload the LittleFS image.");
      return;
    }
    server.sendHeader("Cache-Control", "no-store");
    server.streamFile(page, "text/html; charset=utf-8");
    page.close();
  });
  server.on("/api/state",HTTP_GET,sendState);
  server.on("/api/start",HTTP_POST,handleStart);
  server.on("/api/finish",HTTP_POST,[]{if(phase==ACTIVE||phase==CALIBRATING)finishSet();sendState();});
  server.on("/api/motor",HTTP_POST,[]{if(phase==ACTIVE||phase==CALIBRATING){server.send(409,"text/plain","Finish exercise before testing motor.");return;}pulseMotor(millis(),"Manual test");sendState();});
  server.onNotFound([]{server.send(404,"text/plain","Not found. Open http://192.168.4.1/");});server.begin();
}
void loop(){
  uint32_t now=millis();serviceMotor(now);server.handleClient();now=millis();serviceMotor(now);
  if(now-lastAccel>=ACCEL_SAMPLE_MS){lastAccel=now;sampleAccel(now);}
  if(now-lastSample>=SAMPLE_MS){lastSample=now;sampleSensors(now);}delay(1);
}
