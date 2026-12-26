#include <WiFi.h>
#include <WebServer.h>
#include <esp_now.h>
#include <esp_wifi.h>

// =================================
// SETTINGS
// =================================

#define CHANNEL 1
#define AP_SSID "Elromman_W_Elbely"
#define AP_PASS "12345678"
#define SEND_INTERVAL 50
#define CONTROL_TIMEOUT 400

// =================================
// CAR ESP32 MAC ADDRESS
// =================================

uint8_t CAR_MAC[] = {0x68, 0xFE, 0x71, 0x87, 0xF1, 0xB8};

// =================================
// ESP-NOW DATA
// =================================

typedef struct __attribute__((packed)) {
  int16_t throttle;
  int16_t steer;
  uint8_t brake;
} ControlData;

ControlData control = {0, 0, 1};
unsigned long lastControlTime = 0, lastSendTime = 0;
bool browserConnected = false;

WebServer server(80);

// =================================
// SEND ESP-NOW DATA
// =================================

void sendControl() {
  esp_err_t result = esp_now_send(CAR_MAC, (uint8_t*)&control, sizeof(control));
  if (result != ESP_OK) Serial.println("ESP-NOW SEND ERROR");
}

// =================================
// HANDLE CONTROL REQUEST
// =================================

void handleControl() {
  if (server.hasArg("t")) control.throttle = constrain(server.arg("t").toInt(), -100, 100);
  if (server.hasArg("s")) control.steer = constrain(server.arg("s").toInt(), -100, 100);
  if (server.hasArg("b")) control.brake = server.arg("b").toInt() ? 1 : 0;

  lastControlTime = millis();
  browserConnected = true;
  sendControl();
  server.send(200, "text/plain", "OK");
}

// =================================
// WEB PAGE
// =================================

const char webpage[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html>
<head>
<meta name="viewport" content="width=device-width,initial-scale=1">
<title>Elromman_W_Elbely</title>
<style>
*{box-sizing:border-box;user-select:none}
body{margin:0;background:#101820;color:white;font-family:Arial;text-align:center;overflow:hidden}
h1{margin:12px 0 4px;font-size:25px}
#status{color:#ff5555;font-size:13px;margin-bottom:12px}
.row{display:flex;justify-content:center;gap:12px}
.main{display:flex;justify-content:space-around;align-items:center;height:65vh;padding:10px}
.section{display:flex;flex-direction:column;align-items:center;gap:12px}
button{border:0;border-radius:15px;color:white;background:#263746;font-size:17px;font-weight:bold;min-width:85px;min-height:65px;padding:12px;touch-action:none}
button:active,button.active{background:#1689d4;transform:scale(.96)}
.speed{min-width:65px;min-height:42px;font-size:13px;border-radius:9px}
#low{background:#18864b}#med{background:#b77b19}#high{background:#b83232}
#park{background:#555}#brake{background:#bd2929;min-width:140px;min-height:55px}
#brake.active{background:red}
.arrow{font-size:28px}
@media(orientation:portrait){button{min-width:65px;min-height:55px}}
</style>
</head>

<body>
<h1>Elromman_W_Elbely</h1>
<div id="status">● No link</div>

<div class="row">
<button class="speed" id="low" onclick="setSpeed(40)">LOW</button>
<button class="speed" id="med" onclick="setSpeed(70)">MED</button>
<button class="speed" id="high" onclick="setSpeed(100)">HIGH</button>
<button class="speed" id="park" onclick="parkCar()">PARK</button>
</div>

<div class="main">
<div class="section">
<h3>STEERING</h3>
<div class="row">
<button id="left">◀</button>
<button id="right">▶</button>
</div>
</div>

<div class="section">
<h3>THROTTLE</h3>
<button id="forward">▲ FORWARD</button>
<button id="backward">▼ BACK</button>
</div>
</div>

<button id="brake">BRAKE</button>

<script>
// =================================
// CONTROL VARIABLES
// =================================

let throttle=0,steer=0,brake=0,speedLimit=40;
let keys={forward:false,backward:false,left:false,right:false};

// =================================
// UPDATE CONTROLS
// =================================

function updateControl(){
  throttle=keys.forward?speedLimit:keys.backward?-speedLimit:0;
  steer=keys.left?-100:keys.right?100:0;
}

// =================================
// KEYBOARD CONTROL
// =================================

function keyDown(e){
  if(["ArrowUp","ArrowDown","ArrowLeft","ArrowRight","Space"].includes(e.code))e.preventDefault();
  if(e.code==="ArrowUp"||e.code==="KeyW")keys.forward=true;
  if(e.code==="ArrowDown"||e.code==="KeyS")keys.backward=true;
  if(e.code==="ArrowLeft"||e.code==="KeyA")keys.left=true;
  if(e.code==="ArrowRight"||e.code==="KeyD")keys.right=true;
  if(e.code==="Space"){brake=1;document.getElementById("brake").classList.add("active")}
  updateControl();
}

function keyUp(e){
  if(e.code==="ArrowUp"||e.code==="KeyW")keys.forward=false;
  if(e.code==="ArrowDown"||e.code==="KeyS")keys.backward=false;
  if(e.code==="ArrowLeft"||e.code==="KeyA")keys.left=false;
  if(e.code==="ArrowRight"||e.code==="KeyD")keys.right=false;
  if(e.code==="Space"){brake=0;document.getElementById("brake").classList.remove("active")}
  updateControl();
}

document.addEventListener("keydown",keyDown);
document.addEventListener("keyup",keyUp);

// =================================
// BUTTON CONTROL
// =================================

function bindButton(id,action){
  let btn=document.getElementById(id);
  btn.addEventListener("pointerdown",e=>{
    e.preventDefault();btn.classList.add("active");
    action(true);btn.setPointerCapture(e.pointerId);
  });
  function release(e){e.preventDefault();btn.classList.remove("active");action(false)}
  btn.addEventListener("pointerup",release);
  btn.addEventListener("pointercancel",release);
  btn.addEventListener("lostpointercapture",release);
}

bindButton("forward",v=>{keys.forward=v;updateControl()});
bindButton("backward",v=>{keys.backward=v;updateControl()});
bindButton("left",v=>{keys.left=v;updateControl()});
bindButton("right",v=>{keys.right=v;updateControl()});
bindButton("brake",v=>{brake=v?1:0});

// =================================
// SPEED AND PARK
// =================================

function setSpeed(v){speedLimit=v;updateControl()}

function parkCar(){
  keys.forward=keys.backward=keys.left=keys.right=false;
  throttle=steer=0;brake=1;
  document.getElementById("brake").classList.add("active");
}

// =================================
// SEND COMMAND
// =================================

let busy=false;

async function sendCommand(){
  if(busy)return;
  busy=true;
  try{
    let r=await fetch(`/c?t=${throttle}&s=${steer}&b=${brake}`,{cache:"no-store"});
    if(r.ok){
      document.getElementById("status").innerHTML="● Connected";
      document.getElementById("status").style.color="#35d66b";
    }
  }catch(e){
    document.getElementById("status").innerHTML="● No link";
    document.getElementById("status").style.color="#ff5555";
  }
  busy=false;
}

// =================================
// SAFETY
// =================================

function releaseAll(){
  keys.forward=keys.backward=keys.left=keys.right=false;
  throttle=steer=0;brake=1;
  document.getElementById("brake").classList.add("active");
}

window.addEventListener("blur",releaseAll);
document.addEventListener("visibilitychange",()=>{if(document.hidden)releaseAll()});
setInterval(sendCommand,120);
</script>
</body>
</html>
)rawliteral";

// =================================
// SETUP
// =================================

void setup(){
  Serial.begin(115200);
  WiFi.mode(WIFI_AP_STA);
  WiFi.setSleep(false);
  WiFi.softAP(AP_SSID,AP_PASS,CHANNEL);

  Serial.println("REMOTE CONTROLLER");
  Serial.println(WiFi.softAPIP());

  if(esp_now_init()!=ESP_OK){
    Serial.println("ESP-NOW INIT FAILED");
    while(true)delay(1000);
  }

  esp_now_peer_info_t peerInfo={};
  memcpy(peerInfo.peer_addr,CAR_MAC,6);
  peerInfo.channel=CHANNEL;
  peerInfo.ifidx=WIFI_IF_STA;
  peerInfo.encrypt=false;

  if(esp_now_add_peer(&peerInfo)!=ESP_OK){
    Serial.println("FAILED TO ADD PEER");
    while(true)delay(1000);
  }

  server.on("/",HTTP_GET,[]{server.send_P(200,"text/html",webpage);});
  server.on("/c",HTTP_GET,handleControl);
  server.begin();

  Serial.println("WEB SERVER READY");
}

// =================================
// LOOP
// =================================

void loop(){
  server.handleClient();
  unsigned long now=millis();

  if(now-lastControlTime>CONTROL_TIMEOUT&&browserConnected){
    control={0,0,1};
    browserConnected=false;
    sendControl();
    Serial.println("BROWSER LOST - FAILSAFE");
  }

  if(now-lastSendTime>=SEND_INTERVAL){
    lastSendTime=now;
    sendControl();
  }
  delay(1);
}