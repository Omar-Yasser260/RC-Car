/*
  MODE 1 - REMOTE CONTROL  |  ESP32 = WiFi bridge ONLY

  The ESP32 does no robot control. It creates the WiFi network, serves the control page,
  and forwards the buttons to the Arduino as a text frame. The Arduino does everything
  (motors, steering, brakes, failsafe).

  Use:  1. Power the robot.  2. Phone/PC: join WiFi "RobotCar" (password 12345678).
        3. Open  http://192.168.4.1  4. Hold the buttons (or use the keyboard on a PC).

  WIRING (ESP32 DevKit / ESP-WROOM-32)
    ESP32 GPIO17 (TX2) ---> Arduino Uno D0 (RX)       <- the only signal wire
    ESP32 GND          ---> common GND (Uno GND)
    ESP32 VIN / 5V     <--- 5V logic rail (the 5V buck), NOT the 3V3 pin
    Leave ESP32 GPIO16 (RX2) and the Uno D1 (TX) unconnected (Uno TX is 5V, it would stress the ESP32).
  Another ESP32 board (S2/S3/C3)? Change UART_TX_PIN / UART_RX_PIN below.

  Frame sent to the Arduino every 50 ms while the page is open:
    C,<throttle -100..100>,<steer -100..100>,<brake 0/1>*<XOR checksum, 2 hex digits>\n
    throttle: + forward, - reverse.   steer: + right, - left.
  If the page stops sending (phone locked, WiFi lost), the ESP32 stops sending frames and the
  Arduino brakes by itself after 300 ms.

  Arduino IDE: Board "ESP32 Dev Module" (esp32 board package by Espressif). No extra libraries.
*/
#include <WiFi.h>
#include <WebServer.h>

#define AP_SSID             "RobotCar"
#define AP_PASS             "12345678"     // at least 8 characters
#define UART_BAUD           57600          // must match LINK_BAUD in the Arduino sketch
#define UART_TX_PIN         17             // -> Arduino D0
#define UART_RX_PIN         16             // not connected
#define FRAME_EVERY_MS      50
#define BROWSER_TIMEOUT_MS  400            // browser silent this long -> stop forwarding

WebServer server(80);

int gThr = 0, gStr = 0, gBrk = 0;
bool gHaveClient = false;
unsigned long gLastRx = 0;
unsigned long gLastSend = 0;

const char PAGE[] PROGMEM = R"rawliteral(<!DOCTYPE html><html><head><meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>Robot</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
html,body{margin:0;height:100%;background:#111;color:#eee;font-family:sans-serif;touch-action:none;user-select:none;-webkit-user-select:none;overflow:hidden}
#app{display:flex;flex-direction:column;height:100%;padding:8px;gap:8px}
#top{display:flex;gap:8px;align-items:center}
#st{padding:8px 12px;border-radius:12px;background:#7a1f1f;font-size:15px;min-width:110px;text-align:center}
#st.ok{background:#1f6b2e}
#main{flex:1;display:flex;gap:8px;min-height:0}
.grp{flex:1;display:flex;gap:8px;min-height:0}
#drive{flex-direction:column}
button{flex:1;font-size:22px;font-weight:bold;border:0;border-radius:16px;background:#2b2f3a;color:#eee;padding:0}
button.on{background:#3b82f6}
#top button{flex:none;min-width:64px;height:46px;font-size:15px;border-radius:12px}
#brake{flex:none;height:90px;background:#7a1f1f}
#brake.on{background:#ef4444}
#park.on{background:#f59e0b;color:#000}
</style></head><body><div id="app">
<div id="top"><div id="st">No link</div>
<button id="s1" class="on">LOW</button><button id="s2">MED</button><button id="s3">HIGH</button>
<button id="park">PARK</button></div>
<div id="main">
<div class="grp" id="steer"><button id="l">LEFT</button><button id="r">RIGHT</button></div>
<div class="grp" id="drive"><button id="f">FORWARD</button><button id="b">BACK</button></div>
</div>
<button id="brake">BRAKE</button>
</div>
<script>
var held={f:0,b:0,l:0,r:0,k:0},park=0,lim=40,last='',busy=false,dirty=false;
function el(i){return document.getElementById(i)}
function state(){
 return {t:((held.f?1:0)-(held.b?1:0))*lim,
         s:((held.r?1:0)-(held.l?1:0))*100,
         b:(held.k||park)?1:0};
}
function ui(){
 var m={f:'f',b:'b',l:'l',r:'r',k:'brake'};
 for(var k in m){el(m[k]).classList.toggle('on',!!held[k])}
 el('park').classList.toggle('on',!!park);
}
function refresh(){
 ui();
 var q=state(),key=q.t+','+q.s+','+q.b;
 if(key!==last){last=key;send()}
}
function send(){
 if(busy){dirty=true;return}
 busy=true;
 var q=state(),ctl=new AbortController(),to=setTimeout(function(){ctl.abort()},700);
 fetch('/c?t='+q.t+'&s='+q.s+'&b='+q.b+'&n='+Date.now(),{cache:'no-store',signal:ctl.signal})
 .then(function(r){if(!r.ok)throw 0;el('st').textContent='Connected';el('st').className='ok'})
 .catch(function(){el('st').textContent='No link';el('st').className=''})
 .finally(function(){clearTimeout(to);busy=false;if(dirty){dirty=false;send()}});
}
setInterval(send,120);
function bind(id,key){
 var b=el(id);
 b.addEventListener('pointerdown',function(e){
  e.preventDefault();
  try{b.setPointerCapture(e.pointerId)}catch(x){}
  held[key]=1;refresh();
 });
 ['pointerup','pointercancel','lostpointercapture'].forEach(function(ev){
  b.addEventListener(ev,function(){held[key]=0;refresh()});
 });
}
bind('f','f');bind('b','b');bind('l','l');bind('r','r');bind('brake','k');
function setLim(v,id){lim=v;['s1','s2','s3'].forEach(function(i){el(i).classList.toggle('on',i===id)});refresh()}
el('s1').onclick=function(){setLim(40,'s1')};
el('s2').onclick=function(){setLim(70,'s2')};
el('s3').onclick=function(){setLim(100,'s3')};
el('park').onclick=function(){park=park?0:1;refresh()};
var km={ArrowUp:'f',w:'f',ArrowDown:'b',s:'b',ArrowLeft:'l',a:'l',ArrowRight:'r',d:'r',' ':'k'};
function keyOf(e){return km[e.key.length===1?e.key.toLowerCase():e.key]}
document.addEventListener('keydown',function(e){var k=keyOf(e);if(k){e.preventDefault();held[k]=1;refresh()}});
document.addEventListener('keyup',function(e){var k=keyOf(e);if(k){held[k]=0;refresh()}});
function clearAll(){held={f:0,b:0,l:0,r:0,k:0};refresh()}
window.addEventListener('blur',clearAll);
document.addEventListener('visibilitychange',function(){if(document.hidden)clearAll()});
refresh();send();
</script></body></html>)rawliteral";

int clampInt(long v, int lo, int hi) {
  if (v < lo) return lo;
  if (v > hi) return hi;
  return (int)v;
}

// Builds "C,thr,str,brk*HH\n". HH = XOR of every character from 'C' up to (not including) '*'.
size_t buildFrame(char *out, size_t cap, int t, int s, int b) {
  char payload[24];
  int n = snprintf(payload, sizeof(payload), "C,%d,%d,%d", t, s, b);
  if (n <= 0 || n >= (int)sizeof(payload)) return 0;
  uint8_t x = 0;
  for (int i = 0; i < n; i++) x ^= (uint8_t)payload[i];
  int m = snprintf(out, cap, "%s*%02X\n", payload, x);
  if (m <= 0 || m >= (int)cap) return 0;
  return (size_t)m;
}

void sendFrame() {
  char line[40];
  size_t n = buildFrame(line, sizeof(line), gThr, gStr, gBrk);
  if (n > 0) Serial2.write((const uint8_t *)line, n);
  gLastSend = millis();
}

void handleRoot() {
  server.sendHeader("Cache-Control", "no-store");
  server.send_P(200, "text/html", PAGE);
}

void handleControl() {
  if (!server.hasArg("t") || !server.hasArg("s") || !server.hasArg("b")) {
    server.send(400, "text/plain", "bad request");
    return;
  }
  gThr = clampInt(server.arg("t").toInt(), -100, 100);
  gStr = clampInt(server.arg("s").toInt(), -100, 100);
  gBrk = (server.arg("b").toInt() != 0) ? 1 : 0;
  gLastRx = millis();
  gHaveClient = true;
  sendFrame();                                   // forward immediately = low latency
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "text/plain", "OK");
}

void handleNotFound() {
  server.send(404, "text/plain", "not found");
}

void setup() {
  Serial.begin(115200);                          // USB debug only
  Serial2.begin(UART_BAUD, SERIAL_8N1, UART_RX_PIN, UART_TX_PIN);

  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS, 1, 0, 2);   // channel 1, visible, max 2 clients
  WiFi.setSleep(false);                          // lower latency
  Serial.println(ok ? "WiFi access point started" : "WiFi access point FAILED");
  Serial.print("Open http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", handleRoot);
  server.on("/c", handleControl);
  server.onNotFound(handleNotFound);
  server.begin();
}

void loop() {
  server.handleClient();
  unsigned long now = millis();
  // keep-alive while the page is open; when the page goes quiet we stop and the Arduino brakes
  if (gHaveClient && (now - gLastRx) < BROWSER_TIMEOUT_MS && (now - gLastSend) >= FRAME_EVERY_MS) {
    sendFrame();
  }
  delay(1);
}