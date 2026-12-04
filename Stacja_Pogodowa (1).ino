#include <Arduino.h>
#include <esp_arduino_version.h>
#include <esp32-hal-cpu.h>
#include <Wire.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <WiFiClientSecure.h>
#include <Preferences.h>
#include <ArduinoJson.h>
#include <Adafruit_BME280.h>
#include <TFT_eSPI.h>
#include <time.h>
#include <sys/time.h>
#include <math.h>
#include <freertos/FreeRTOS.h>
#include <freertos/queue.h>
#include <freertos/task.h>
#include <stdint.h>

static const int SDA_PIN = 42;
static const int SCL_PIN = 41;
static const float SHUNT_OHM = 0.1f;
static const uint8_t MAX_ADDR = 0x36;
static const uint8_t INA_ADDR[2] = {0x40, 0x41};
static const bool INA_U5_CH3_ODWROCONY = true;

static const char *AP_NAME = "StacjaPogodowa";
static const char *AP_PASS = "ZMIEN_HASLO_AP"; // Wpisz wlasne haslo (minimum 8 znakow).

TFT_eSPI tft;
Adafruit_BME280 bme;
WebServer server(80);
Preferences settings;

bool bmeOK = false;

struct INAChannel {
  float voltage = NAN;
  float current = NAN;
  float power = NAN;
  bool ok = false;
};

INAChannel ina[2][3];
bool inaOK[2] = {false, false};
bool maxOK = false;

float batteryV = NAN, batterySOC = NAN;
float inTemp = NAN, inHumidity = NAN, inPressure = NAN;

uint8_t currentPage = 0;

String homeSSID, homePass;
String city = "Gdansk";
String weatherDescription = "Brak danych";
float outTemp = NAN, outHumidity = NAN, outWind = NAN;
int outCode = -1;
bool outIsDay = true;
bool weatherHasUpdate = false;
uint32_t lastWeatherUpdatedMs = 0;
time_t lastWeatherUpdatedAt = 0;

bool weatherOK = false;
bool ntpReady = false;
bool previousInternet = false;
bool reconnectRequested = false;

unsigned long lastMeasure = 0;
unsigned long lastClock = 0;
unsigned long lastWeatherTry = 0;
unsigned long lastWifiTry = 0;

bool ecoMode = false;
bool samplePending = false;
uint32_t lastMeasuredAt = 0;
uint32_t measurementSequence = 0;
static const uint32_t NORMAL_MEASURE_MS = 2000UL;
static const uint32_t ECO_MEASURE_MS = 60000UL;
static const uint8_t ECO_BRIGHTNESS_PERCENT = 65;

static const int BACKLIGHT_PWM_PIN = -1;
static const bool BACKLIGHT_ACTIVE_HIGH = true;
bool backlightPWMReady = false;

static const uint32_t ECO_CPU_MHZ = 80;
static const uint32_t AP_GRACE_MS = 30000UL;
static const uint32_t NETWORK_RETRY_MS = 5000UL;
uint32_t normalCpuMHz = 240;
bool accessPointActive = false;
bool lastNetworkConnected = false;
bool apShutdownCountdown = false;
uint32_t apShutdownStarted = 0;
bool networkAttempted = false;
uint32_t lastNetworkAttempt = 0;
int appliedWifiSleep = -1;
String localAPAddress = "192.168.4.1";

uint32_t weatherIntervalMs() {
  return ecoMode ? 1800000UL : 600000UL;
}

uint32_t apiPollIntervalMs() {
  return ecoMode ? 10000UL : 2000UL;
}

void applyCpuPowerMode() {
  const uint32_t wanted = ecoMode ? ECO_CPU_MHZ : normalCpuMHz;
  if (getCpuFrequencyMhz() != wanted && !setCpuFrequencyMhz(wanted))
    Serial.println("Nie zmieniono taktowania procesora.");
}

bool networkRetryAllowed(uint32_t now) {
  return !networkAttempted || uint32_t(now-lastNetworkAttempt) >= NETWORK_RETRY_MS;
}

void applyRadioPowerMode(bool connected) {

  const wifi_ps_type_t wanted = ecoMode && connected && WiFi.getMode() == WIFI_STA
      ? WIFI_PS_MIN_MODEM : WIFI_PS_NONE;
  if (appliedWifiSleep == int(wanted)) return;
  if (WiFi.setSleep(wanted)) appliedWifiSleep = int(wanted);
}

void serviceNetworkPowerMode(uint32_t now, bool connected) {
  if (connected != lastNetworkConnected) {
    lastNetworkConnected = connected;
    networkAttempted = false;
  }
  if (!ecoMode || !connected) {
    apShutdownCountdown = false;
    if (!accessPointActive && networkRetryAllowed(now)) {
      networkAttempted = true;
      lastNetworkAttempt = now;
      if (WiFi.mode(WIFI_AP_STA) && WiFi.softAP(AP_NAME, AP_PASS)) {
        accessPointActive = true;
        localAPAddress = WiFi.softAPIP().toString();
        appliedWifiSleep = -1;
        Serial.println("Dostep lokalny: http://" + localAPAddress);
      } else Serial.println("Nie uruchomiono sieci lokalnej; ponowna proba za 5 s.");
    }
  } else if (accessPointActive || WiFi.getMode() != WIFI_STA) {
    if (!apShutdownCountdown) {
      apShutdownCountdown = true;
      apShutdownStarted = now;
    }

    if (uint32_t(now-apShutdownStarted) >= AP_GRACE_MS && networkRetryAllowed(now)) {
      networkAttempted = true;
      lastNetworkAttempt = now;
      if (WiFi.mode(WIFI_STA)) {
        accessPointActive = false;
        apShutdownCountdown = false;
        appliedWifiSleep = -1;
        Serial.println("ECO: strona przez domowe Wi-Fi: http://" + WiFi.localIP().toString());
      } else Serial.println("Nie wylaczono sieci lokalnej; ponowna proba za 5 s.");
    }
  }
  applyRadioPowerMode(connected);
}

void configureBmeForMode() {
  if (!bmeOK) return;
  if (ecoMode) bme.setSampling(Adafruit_BME280::MODE_FORCED,
      Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::SAMPLING_X1,
      Adafruit_BME280::SAMPLING_X1, Adafruit_BME280::FILTER_OFF);
  else bme.setSampling();
}

uint32_t measureIntervalMs() {
  return ecoMode ? ECO_MEASURE_MS : NORMAL_MEASURE_MS;
}

uint8_t targetBrightnessPercent() {
  return ecoMode ? ECO_BRIGHTNESS_PERCENT : 100;
}

void applyBacklight() {
  if (!backlightPWMReady) return;
  uint32_t duty = (uint32_t(targetBrightnessPercent()) * 255 + 50) / 100;
  if (!BACKLIGHT_ACTIVE_HIGH) duty = 255-duty;
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  ledcWrite(BACKLIGHT_PWM_PIN, duty);
#else
  ledcWrite(7, duty);
#endif
}

void initBacklight() {
  if (BACKLIGHT_PWM_PIN < 0) return;
  pinMode(BACKLIGHT_PWM_PIN, OUTPUT);
  digitalWrite(BACKLIGHT_PWM_PIN, BACKLIGHT_ACTIVE_HIGH ? HIGH : LOW);
#if ESP_ARDUINO_VERSION_MAJOR >= 3
  backlightPWMReady = ledcAttach(BACKLIGHT_PWM_PIN, 5000, 8);
#else
  backlightPWMReady = ledcSetup(7, 5000, 8) > 0;
  if (backlightPWMReady) ledcAttachPin(BACKLIGHT_PWM_PIN, 7);
#endif
  applyBacklight();
}

void powerState(JsonDocument &doc) {
  doc["eco"] = ecoMode;
  doc["measureIntervalSeconds"] = measureIntervalMs()/1000;
  doc["brightnessSupported"] = backlightPWMReady;
  doc["brightnessPercent"] = backlightPWMReady ? targetBrightnessPercent() : 100;
  doc["ecoBrightnessTarget"] = ECO_BRIGHTNESS_PERCENT;
  doc["apiPollSeconds"] = apiPollIntervalMs()/1000;
  doc["weatherIntervalMinutes"] = weatherIntervalMs()/60000;
  doc["cpuMHz"] = getCpuFrequencyMhz();
  doc["online"] = WiFi.status() == WL_CONNECTED;
  doc["ssid"] = WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("");
  doc["stationIP"] = WiFi.status() == WL_CONNECTED ? WiFi.localIP().toString() : String("");
  doc["apIP"] = localAPAddress;
  doc["apActive"] = accessPointActive;
}

const char WEB_PAGE[] PROGMEM =R"PAGE(
<!doctype html>
<html lang="pl">
<head>
<meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<meta name="theme-color" content="#e8e5d8"><title>Stacja pogodowa</title>
<style>
:root{color-scheme:light;--bg:#f2f0e7;--paper:#e8e5d8;--ink:#20251d;--muted:#646957;--line:#b5bba2;--accent:#4c6334;--soft:#dde2cd;--bad:#a83d2b}
*{box-sizing:border-box}body{margin:0;background:var(--bg);color:var(--ink);font:16px "Segoe UI",Arial,sans-serif}button,input{font:inherit}button{cursor:pointer}main{max-width:960px;margin:32px auto;padding:24px 32px 30px;background:var(--paper);border:1px solid var(--line);box-shadow:0 10px 40px #303b1710}.top{display:flex;align-items:center;justify-content:space-between;gap:16px;padding-bottom:18px;border-bottom:2px solid var(--accent)}.brand{font-size:12px;text-transform:uppercase;letter-spacing:.15em;margin-bottom:6px;color:var(--muted)}.date{font-size:15px;font-variant-numeric:tabular-nums}.wifi{font-size:14px;max-width:52%;overflow-wrap:anywhere;text-align:right}.wifi svg{width:17px;height:17px;vertical-align:-3px;margin-right:5px;color:var(--accent)}.bar{display:flex;align-items:center;gap:20px;justify-content:space-between;border-bottom:1px solid var(--line)}.tabs{display:flex;gap:24px}.tab{padding:16px 2px 13px;background:none;border:0;border-bottom:3px solid transparent;color:var(--muted);font-size:16px}.tab.active{color:var(--ink);border-color:var(--accent)}.mode{border:1px solid var(--accent);border-radius:3px;padding:8px 13px;background:transparent;color:var(--accent);font-size:13px;font-weight:600;min-width:130px}.mode[aria-pressed="true"]{background:var(--accent);color:#faf9f3}.mode:disabled{opacity:.6;cursor:wait}.modeInfo{color:var(--muted);font-size:12px;min-height:18px;text-align:right;margin:9px 0 0}.hero{text-align:center;padding:20px 0 22px;border-bottom:1px solid var(--accent)}h1{font-size:20px;font-weight:400;margin:0 0 8px}.value{font-variant-numeric:tabular-nums;letter-spacing:-.04em;font-weight:400;line-height:1.1}.hero .value{font-size:clamp(65px,12vw,100px);margin-top:8px}.metrics{display:grid;grid-template-columns:1fr 1fr;padding:17px 0;border-bottom:1px solid var(--accent)}.metric{text-align:center;padding:0 10px}.metric+.metric{border-left:1px solid var(--line)}.label{color:var(--muted);font-size:14px}.metric .value{font-size:clamp(26px,5vw,41px);margin-top:6px;white-space:nowrap}.support{display:grid;grid-template-columns:minmax(230px,1fr) minmax(0,2fr);border-bottom:1px solid var(--accent);padding:23px 0}.battery{padding:0 20px 0 4px;display:flex;flex-direction:column;justify-content:center}.batteryTop{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap;margin:12px 0 20px}.soc{font-size:48px;font-variant-numeric:tabular-nums;letter-spacing:-.04em}.batteryBody{width:112px;height:35px;border:2px solid var(--ink);padding:3px;border-radius:4px;position:relative;flex-shrink:0;margin-right:7px}.batteryBody:after{content:"";position:absolute;right:-7px;top:8px;width:5px;height:15px;background:var(--ink);border-radius:0 2px 2px 0}.batteryFill{height:100%;width:0;background:var(--accent);transition:width .3s ease}.voltage{display:flex;justify-content:space-between;gap:14px;align-items:baseline;border-top:1px solid var(--line);padding-top:11px;font-size:13px;color:var(--muted)}.voltage strong{font-size:18px;font-weight:500;color:var(--ink);white-space:nowrap;font-variant-numeric:tabular-nums}.outside{min-width:0;border-left:1px solid var(--line);padding-left:24px}.weatherUpdated{font-size:12px;color:var(--muted);margin-top:12px;font-variant-numeric:tabular-nums}.sectionTitle{font-size:14px;color:var(--muted);margin:0 0 16px;font-weight:400}.outTop{display:flex;align-items:center;justify-content:space-between;gap:18px}.city{font-size:22px;margin:0 0 6px;font-weight:500;overflow-wrap:anywhere}.outTemp{font-size:49px;margin:7px 0}.condition{font-size:14px;color:var(--muted)}.weatherIcon{width:96px;height:80px;color:var(--ink);flex-shrink:0}.weatherIcon svg{width:100%;height:100%}.outDetails{display:flex;gap:28px;margin:18px 0;color:var(--muted);font-size:14px}.outDetails strong{font-weight:500;color:var(--ink);margin-left:5px;font-variant-numeric:tabular-nums}form{display:flex;gap:10px;flex-wrap:wrap}input{min-width:140px;flex:1;background:#f5f3eb;color:var(--ink);border:1px solid var(--line);border-radius:3px;padding:11px 12px}input:focus{outline:2px solid var(--accent);outline-offset:1px}.submit{border:1px solid var(--accent);background:var(--accent);color:#faf9f3;border-radius:3px;padding:10px 17px;font-size:14px}.msg{font-size:13px;color:var(--accent);min-height:1.3em;margin:9px 0 0}.energyTitle{font-size:20px;font-weight:400;margin:24px 0 6px}.energy{overflow-x:auto}table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums;white-space:nowrap}th,td{text-align:right;padding:17px 9px;border-bottom:1px solid var(--line)}th{font-size:12px;color:var(--muted);font-weight:400}td{font-size:16px}th:first-child,td:first-child{text-align:left;padding-left:0}th:last-child,td:last-child{padding-right:0}tbody tr:nth-child(3) td{border-bottom:1px solid var(--accent)}.freshness{color:var(--muted);font-size:12px;margin-top:14px}details{margin-top:28px;border-top:1px solid var(--line);padding-top:18px}summary{color:var(--accent);font-size:14px;cursor:pointer}.note{font-size:13px;line-height:1.5;color:var(--muted)}.demo{font-size:12px;color:var(--accent);border-bottom:1px solid var(--line);padding-bottom:14px;margin-bottom:18px}[hidden]{display:none!important}button:focus-visible,summary:focus-visible{outline:2px solid var(--accent);outline-offset:3px}
@media(max-width:600px){main{margin:0;border:0;box-shadow:none;padding:20px 18px 26px;min-height:100vh}.top{gap:12px}.brand{font-size:10px}.date{font-size:12px}.wifi{font-size:12px}.bar{gap:10px}.tabs{gap:20px}.tab{font-size:15px}.mode{min-width:118px;padding:8px 10px;font-size:12px}.hero{padding-top:22px}h1{font-size:18px}.metric .label{font-size:12px}.metric .value{font-size:clamp(23px,6.4vw,36px)}.support{grid-template-columns:1fr;gap:22px}.battery{padding:0 4px}.batteryTop{margin:10px 0 16px}.batteryBody{width:132px}.outside{border-left:0;border-top:1px solid var(--line);padding:22px 0 0}.outDetails{gap:18px;font-size:13px}.weatherIcon{width:78px}.outTemp{font-size:44px}th,td{padding:14px 7px}th{font-size:10px}td{font-size:14px}}
</style>
</head>
<body><main>
<div id="demo" class="demo" hidden>Podgląd wyglądu · przykładowe dane</div>
<header class="top"><div><div class="brand">Stacja pogodowa</div><div id="datetime" class="date">--</div></div><div class="wifi"><svg viewBox="0 0 24 24" aria-hidden="true" fill="none" stroke="currentColor" stroke-width="1.8" stroke-linecap="round"><path d="M3 8a14 14 0 0 1 18 0M6 12a9 9 0 0 1 12 0M9 16a4 4 0 0 1 6 0"/><circle cx="12" cy="20" r="1" fill="currentColor"/></svg><span id="wifi">Wi-Fi: —</span></div></header>
<div class="bar"><nav class="tabs" aria-label="Karty"><button class="tab active" id="tabWeather" type="button" aria-selected="true">Pogoda</button><button class="tab" id="tabEnergy" type="button" aria-selected="false">Energia</button></nav><button id="modeBtn" class="mode" type="button" aria-pressed="false">Włącz tryb ECO</button></div>
<div class="modeInfo" id="modeInfo">Pomiary co 2 s</div>
<p id="networkHint" class="note" role="status" hidden></p>
<div id="pages">
<section id="weatherPage">
<div class="hero"><h1>W pomieszczeniu</h1><div id="temp" class="value">--</div></div>
<div class="metrics"><div class="metric"><div class="label">Wilgotność</div><div id="hum" class="value">--</div></div><div class="metric"><div class="label">Ciśnienie</div><div id="pres" class="value">--</div></div></div>
<div class="support"><section class="battery" aria-label="Akumulator"><div class="label">Akumulator</div><div class="batteryTop"><div id="soc" class="soc">--</div><div class="batteryBody" aria-hidden="true"><div id="batteryFill" class="batteryFill"></div></div></div><div class="voltage"><span>Napięcie akumulatora</span><strong id="batV">--</strong></div></section>
<section class="outside"><h2 class="sectionTitle">Pogoda dla lokalizacji</h2><div class="outTop"><div><h3 id="city" class="city">Wybierz miejscowość</h3><div id="outTemp" class="outTemp value">--</div><div id="condition" class="condition">Oczekiwanie na dane</div></div><div id="weatherIcon" class="weatherIcon" aria-hidden="true"></div></div><div id="weatherUpdated" class="weatherUpdated">Aktualizacja: --:--</div><div class="outDetails"><span>Wilgotność <strong id="outHum">--</strong></span><span>Wiatr <strong id="outWind">--</strong></span></div><form id="cityForm"><input id="cityInput" aria-label="Miejscowość" maxlength="70" required placeholder="Wpisz miejscowość"><button class="submit" type="submit">Pokaż pogodę</button></form><div id="cityMsg" class="msg" role="status"></div></section></div>
</section>
<section id="energyPage" hidden><h1 class="energyTitle">Pomiary energii</h1><div class="energy"><table><thead><tr><th>Odbiornik / tor</th><th>Napięcie [V]</th><th>Prąd [mA]</th><th>Moc [mW]</th></tr></thead><tbody id="inaRows"></tbody></table></div><p id="freshness" class="freshness"></p></section>
</div>
<details><summary>Ustawienia Wi-Fi</summary><p class="note">Połącz stację z siecią Wi-Fi 2,4 GHz, aby pobierać pogodę i aktualny czas.</p><form id="wifiForm"><input id="ssid" aria-label="Nazwa sieci Wi-Fi" required maxlength="32" placeholder="Nazwa sieci Wi-Fi" autocomplete="off"><input id="password" aria-label="Hasło Wi-Fi" type="password" maxlength="64" placeholder="Hasło Wi-Fi" autocomplete="off"><button class="submit" type="submit">Połącz stację</button></form><div id="wifiMsg" class="msg" role="status"></div></details>
</main>
<script>
const $=id=>document.getElementById(id),demoMode=location.protocol==='file:'||new URLSearchParams(location.search).has('demo');
let activePage=0,timeWasSent=false,refreshing=false,swipeStart=null,ecoMode=false,modeBusy=false,modeGeneration=0,refreshTimer=null,refreshDelayMs=2000,refreshAgain=false;
const put=(id,text)=>{if($(id).textContent!==text)$(id).textContent=text};
function setPage(n){activePage=n;['weatherPage','energyPage'].forEach((id,i)=>$(id).hidden=i!==n);['tabWeather','tabEnergy'].forEach((id,i)=>{$(id).classList.toggle('active',i===n);$(id).setAttribute('aria-selected',String(i===n))})}
$('tabWeather').onclick=()=>setPage(0);$('tabEnergy').onclick=()=>setPage(1);
$('pages').addEventListener('touchstart',e=>{if(e.target.closest('input,button,form'))return;const t=e.changedTouches[0];swipeStart={x:t.clientX,y:t.clientY,time:Date.now()}},{passive:true});
$('pages').addEventListener('touchend',e=>{if(!swipeStart)return;const t=e.changedTouches[0],dx=t.clientX-swipeStart.x,dy=t.clientY-swipeStart.y;if(Math.abs(dx)>70&&Math.abs(dx)>Math.abs(dy)*1.5&&Date.now()-swipeStart.time<1500)setPage(1-activePage);swipeStart=null},{passive:true});
function dateTick(){put('datetime',new Intl.DateTimeFormat('pl-PL',{day:'2-digit',month:'2-digit',year:'numeric',hour:'2-digit',minute:'2-digit',second:'2-digit',timeZone:'Europe/Warsaw'}).format(new Date()))}dateTick();setInterval(dateTick,1000);
function number(n,d=1){return typeof n==='number'&&Number.isFinite(n)?n.toLocaleString('pl-PL',{minimumFractionDigits:d,maximumFractionDigits:d}):'--'}
function show(id,n,unit,d=1){put(id,number(n,d)+(typeof n==='number'&&Number.isFinite(n)?' '+unit:''))}
function icon(c,isDay=true){
const cloud='<path d="M24 55h39a13 13 0 0 0 0-26 19 19 0 0 0-36-3 15 15 0 0 0-3 29Z" fill="var(--paper)"/>';
const sun='<circle cx="33" cy="27" r="12" fill="var(--soft)"/><path d="M33 6V1M33 53v-6M12 27H6M59 27h-5M18 12l-4-4M52 46l-4-4M48 12l4-4M18 42l-4 4"/>';
const moon='<path d="M43 8a20 20 0 1 0 9 33A19 19 0 0 1 43 8Z" fill="var(--soft)"/><path d="M65 8v10M60 13h10"/>';
const sky=isDay?sun:moon;
let body=c===0?sky:(c===1||c===2?sky+cloud:cloud);
if((c>=51&&c<=67)||(c>=80&&c<=82))body+='<path d="M27 64l-3 6M43 64l-3 6M59 64l-3 6"/>';
if(c===56||c===57||c===66||c===67)body+='<path d="M21 77h43"/>';
if(c===71||c===73||c===75||c===77||c===85||c===86)body+='<path d="M30 63v9M26 67h8M51 63v9M47 67h8"/>';
if(c===95||c===96||c===97||c===99)body+='<path d="m45 58-7 10h8l-6 11"/>';
if(c===96||c===99)body+='<circle cx="24" cy="69" r="2"/><circle cx="62" cy="69" r="2"/>';
if(c===45||c===48)body+='<path d="M19 64h53M25 71h40"/>';
if(c<0)body='<path d="M28 25a14 14 0 0 1 28 0c0 10-14 10-14 20M42 57v1"/>';
return '<svg viewBox="0 0 90 82" fill="none" stroke="currentColor" stroke-width="2" stroke-linecap="round" stroke-linejoin="round">'+body+'</svg>';
}
function applyMode(d){ecoMode=d.eco===true;$('modeBtn').setAttribute('aria-pressed',String(ecoMode));put('modeBtn',ecoMode?'Wyłącz tryb ECO':'Włącz tryb ECO');refreshDelayMs=(Number.isFinite(d.apiPollSeconds)?d.apiPollSeconds:(ecoMode?10:2))*1000;let info='Pomiary co '+(Number.isFinite(d.measureIntervalSeconds)?d.measureIntervalSeconds:(ecoMode?60:2))+' s';if(d.brightnessSupported)info+=' · jasność '+d.brightnessPercent+'%';else if(ecoMode)info+=' · podświetlenie stałe';put('modeInfo',info);applyNetworkHint(d)}
function applyNetworkHint(d){const hint=$('networkHint'),ip=String(d.stationIP||'');if(!demoMode&&d.eco&&d.online&&d.apActive&&location.hostname===d.apIP&&/^\d{1,3}(\.\d{1,3}){3}$/.test(ip)){hint.replaceChildren(document.createTextNode('W ECO własna sieć stacji zostanie wyłączona. Połącz się z Wi-Fi: '+(d.ssid||'domowe')+'. Strona stacji: '));const link=document.createElement('a');link.href='http://'+ip+'/';link.textContent=link.href;hint.append(link);hint.hidden=false}else hint.hidden=true}
function scheduleRefresh(delay=refreshDelayMs){if(demoMode)return;clearTimeout(refreshTimer);refreshTimer=setTimeout(refresh,delay)}
function applyData(d){show('temp',d.temp,'°C');show('hum',d.hum,'%',1);show('pres',d.pres,'hPa',1);show('batV',d.batV,'V',2);show('soc',d.soc,'%',0);const soc=typeof d.soc==='number'&&Number.isFinite(d.soc)?Math.max(0,Math.min(100,d.soc)):0;$('batteryFill').style.width=soc+'%';$('batteryFill').style.background=soc<20?'var(--bad)':'var(--accent)';put('wifi',d.online?'Wi-Fi: '+(d.ssid||'—'):'Wi-Fi: brak połączenia');put('city',d.city||'Wybierz miejscowość');show('outTemp',d.outTemp,'°C');show('outHum',d.outHum,'%',0);show('outWind',d.outWind,'km/h');put('condition',d.weatherOK?d.condition:(d.weatherBusy?'Pobieranie pogody':(d.online?'Brak aktualnych danych':'Brak połączenia z internetem')));put('weatherUpdated',(d.weatherOK?'Aktualizacja: ':'Ostatnia aktualizacja: ')+(d.weatherUpdatedTime||'--:--'));const code=d.weatherOK?d.code:-1,iconKey=String(code)+(d.isDay===false?':night':':day');if($('weatherIcon').dataset.code!==iconKey){$('weatherIcon').dataset.code=iconKey;$('weatherIcon').innerHTML=icon(code,d.isDay!==false)}if(d.weatherMessage)put('cityMsg',d.weatherMessage);const list=Array.isArray(d.ina)?d.ina:[];if($('inaRows').children.length!==list.length){$('inaRows').replaceChildren(...list.map(()=>{const tr=document.createElement('tr');for(let i=0;i<4;i++)tr.append(document.createElement('td'));return tr}))}list.forEach((c,i)=>{const cells=$('inaRows').children[i].children;[c.name,number(c.v,2),number(c.i,1),number(c.p,1)].forEach((v,j)=>{if(cells[j].textContent!==v)cells[j].textContent=v})});if(!modeBusy)applyMode(d);const age=typeof d.sampleAgeSeconds==='number'?d.sampleAgeSeconds:null;put('freshness',age===null?'Oczekiwanie na pomiar.':'Ostatni pomiar: '+(age<2?'przed chwilą':age+' s temu')+'.');if(!d.clockReady&&!timeWasSent&&!demoMode){timeWasSent=true;syncTime()}}
async function post(path,data){const r=await fetch(path,{method:'POST',headers:{'Content-Type':'application/x-www-form-urlencoded'},body:new URLSearchParams(data)});const text=await r.text();if(!r.ok)throw Error(text);return text}
async function syncTime(){try{await post('/time',{epoch:String(Math.floor(Date.now()/1000))})}catch(e){timeWasSent=false}}
async function refresh(){if(demoMode)return;clearTimeout(refreshTimer);if(refreshing){refreshAgain=true;return}refreshing=true;const generation=modeGeneration,controller=new AbortController(),timeout=setTimeout(()=>controller.abort(),5000);try{const r=await fetch('/api',{cache:'no-store',signal:controller.signal});if(!r.ok)throw Error();const data=await r.json();if(generation===modeGeneration)applyData(data)}catch(e){put('wifi','Brak odpowiedzi stacji')}finally{clearTimeout(timeout);refreshing=false;if(refreshAgain){refreshAgain=false;scheduleRefresh(0)}else scheduleRefresh()}}
$('modeBtn').onclick=async()=>{if(modeBusy)return;clearTimeout(refreshTimer);modeBusy=true;modeGeneration++;$('modeBtn').disabled=true;try{const wanted=!ecoMode;if(demoMode)applyMode({eco:wanted,brightnessSupported:false});else applyMode(JSON.parse(await post('/mode',{mode:wanted?'eco':'normal'})))}catch(e){put('modeInfo','Nie zmieniono trybu. Spróbuj ponownie.')}finally{modeBusy=false;modeGeneration++;$('modeBtn').disabled=false;refresh()}};
$('wifiForm').onsubmit=async e=>{e.preventDefault();try{put('wifiMsg',demoMode?'Podgląd: ustawienia nie są zapisywane.':await post('/wifi',{ssid:$('ssid').value,password:$('password').value}))}catch(e){put('wifiMsg',e.message)}};
$('cityForm').onsubmit=async e=>{e.preventDefault();try{put('cityMsg',demoMode?'Podgląd: wyświetlane są przykładowe dane.':await post('/city',{city:$('cityInput').value}))}catch(e){put('cityMsg',e.message)}};
if(demoMode){$('demo').hidden=false;applyData({temp:22.4,hum:45.3,pres:1013.2,batV:3.92,soc:77,isDay:true,weatherUpdatedTime:'13:40',online:true,ssid:'Piętro',eco:false,brightnessSupported:false,city:'Warszawa',weatherOK:true,outTemp:8.6,outHum:79,outWind:12.4,condition:'Mżawka',code:53,clockReady:true,sampleAgeSeconds:0,ina:[{name:'ESP32',v:3.3,i:112.4,p:370.9},{name:'Ekran',v:3.29,i:84.8,p:279},{name:'BME280',v:3.3,i:0.4,p:1.3},{name:'Wejście USB',v:5.06,i:288.2,p:1458.3},{name:'Akumulator',v:3.92,i:-74.6,p:-292.4},{name:'Przetwornica',v:4.17,i:206.8,p:862.4}]})}else{refresh()}
</script></body></html>

)PAGE";

bool readReg(uint8_t address, uint8_t reg, uint16_t &val) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  if (Wire.endTransmission(false) != 0) return false;
  if (Wire.requestFrom(address, (uint8_t)2) != 2) return false;
  val = (uint16_t(Wire.read()) << 8) | Wire.read();
  return true;
}

uint16_t inaNormalConfig[2] = {0x7127, 0x7127};
bool inaConfigValid[2] = {false, false};
bool inaConfigApplied[2] = {false, false};
bool inaCyclePending[2] = {false, false};
bool inaCycleReady[2] = {true, true};
uint32_t inaCycleStarted = 0, lastInaPoll = 0;

bool writeReg(uint8_t address, uint8_t reg, uint16_t value) {
  Wire.beginTransmission(address);
  Wire.write(reg);
  Wire.write(uint8_t(value >> 8));
  Wire.write(uint8_t(value));
  return Wire.endTransmission() == 0;
}

void initInaPowerControl() {
  for (int d=0; d<2; ++d) {
    uint16_t config = 0;
    inaConfigValid[d] = inaOK[d] && readReg(INA_ADDR[d], 0x00, config);
    if (inaConfigValid[d]) {

      inaNormalConfig[d] = (config & 0x7FF8) | 0x0007;
      inaConfigApplied[d] = true;
    }
  }
}

void configureInaForMode() {
  for (int d=0; d<2; ++d) {
    inaCyclePending[d] = false;
    if (!inaConfigValid[d]) {
      inaCycleReady[d] = false;
      continue;
    }
    const uint16_t config = ecoMode ? inaNormalConfig[d] & 0xFFF8 : inaNormalConfig[d];
    inaConfigApplied[d] = writeReg(INA_ADDR[d], 0x00, config);
    inaCycleReady[d] = !ecoMode && inaConfigApplied[d];
    if (!inaConfigApplied[d]) Serial.printf("INA 0x%02X: nie ustawiono trybu.\n", INA_ADDR[d]);
  }
}

uint32_t inaConversionTimeoutMs(uint16_t config) {
  static const uint16_t ctUs[8] = {140, 204, 332, 588, 1100, 2116, 4156, 8244};
  static const uint16_t averages[8] = {1, 4, 16, 64, 128, 256, 512, 1024};
  uint32_t channels = ((config >> 14)&1) + ((config >> 13)&1) + ((config >> 12)&1);
  uint32_t us = uint32_t(ctUs[(config >> 6)&7] + ctUs[(config >> 3)&7]) *
      averages[(config >> 9)&7] * channels;
  return ((us+999)/1000)*12/10 + 20;
}

void beginInaSample(uint32_t now) {
  inaCycleStarted = now;
  lastInaPoll = now-10;
  for (int d=0; d<2; ++d) {
    inaCyclePending[d] = false;
    if (!inaConfigValid[d] && inaOK[d]) {
      uint16_t config = 0;
      if (readReg(INA_ADDR[d], 0x00, config)) {
        inaNormalConfig[d] = (config & 0x7FF8) | 0x0007;
        inaConfigValid[d] = true;
        inaConfigApplied[d] = false;
      }
    }
    if (!ecoMode) {
      if (inaConfigValid[d] && !inaConfigApplied[d])
        inaConfigApplied[d] = writeReg(INA_ADDR[d], 0x00, inaNormalConfig[d]);
      inaCycleReady[d] = inaConfigValid[d] && inaConfigApplied[d];
      continue;
    }
    inaCycleReady[d] = false;
    if (inaConfigValid[d]) {

      inaConfigApplied[d] = writeReg(INA_ADDR[d], 0x00, (inaNormalConfig[d]&0xFFF8)|3);
      inaCyclePending[d] = inaConfigApplied[d];
    }
  }
}

bool inaSampleReady(uint32_t now) {
  if (!ecoMode) return true;
  if (uint32_t(now-lastInaPoll) >= 10) {
    lastInaPoll = now;
    for (int d=0; d<2; ++d) {
      if (!inaCyclePending[d]) continue;
      uint16_t status = 0;
      if (!readReg(INA_ADDR[d], 0x0F, status)) {
        inaCyclePending[d] = false;
        writeReg(INA_ADDR[d], 0x00, inaNormalConfig[d]&0xFFF8);
      } else if (status & 0x0001) {

        inaCycleReady[d] = true;
        inaCyclePending[d] = false;
      } else if (uint32_t(now-inaCycleStarted) >= inaConversionTimeoutMs(inaNormalConfig[d])) {
        inaCyclePending[d] = false;
        writeReg(INA_ADDR[d], 0x00, inaNormalConfig[d]&0xFFF8);
        Serial.printf("INA 0x%02X: przekroczony czas konwersji.\n", INA_ADDR[d]);
      }
    }
  }
  return !inaCyclePending[0] && !inaCyclePending[1];
}

bool checkINA(uint8_t address) {
  uint16_t manufacturer = 0, device = 0;
  return readReg(address, 0xFE, manufacturer) &&
         readReg(address, 0xFF, device) &&
         manufacturer == 0x5449 && device == 0x3220;
}

void readINA(int device, int channel) {
  INAChannel &c = ina[device][channel];
  c = INAChannel();
  if (!inaOK[device] || !inaCycleReady[device]) return;

  uint8_t regShunt = 0x01 + 2 * channel;
  uint8_t regBus = regShunt + 1;
  uint16_t rawShunt = 0, rawBus = 0;

  c.ok = readReg(INA_ADDR[device], regShunt, rawShunt) &&
         readReg(INA_ADDR[device], regBus, rawBus);
  if (!c.ok) return;

  float shuntMillivolts = (int16_t(rawShunt) >> 3) * 0.040f;
  c.voltage = (int16_t(rawBus) >> 3) * 0.008f;
  c.current = shuntMillivolts / SHUNT_OHM;

  if (device == 1 && channel == 2 && INA_U5_CH3_ODWROCONY)
    c.current = -c.current;

  c.power = c.voltage * c.current;
}

void measure() {
  if (bmeOK) {
    if (!ecoMode || bme.takeForcedMeasurement()) {
      inTemp = bme.readTemperature();
      inHumidity = bme.readHumidity();
      inPressure = bme.readPressure() / 100.0f;
    } else inTemp = inHumidity = inPressure = NAN;
  } else {
    inTemp = inHumidity = inPressure = NAN;
  }

  for (int device = 0; device < 2; ++device)
    for (int channel = 0; channel < 3; ++channel)
      readINA(device, channel);

  uint16_t vcellRaw = 0, socRaw = 0;

  maxOK = readReg(MAX_ADDR, 0x02, vcellRaw) &&
          readReg(MAX_ADDR, 0x04, socRaw);

  if (maxOK) {

    batteryV = (vcellRaw >> 4) * 0.00125f;
    batterySOC = socRaw / 256.0f;

    if (batterySOC > 100.0f) batterySOC = 100.0f;
  } else {
    batteryV = batterySOC = NAN;
  }

  lastMeasuredAt = millis();
  ++measurementSequence;
}

String urlEncode(const String &src) {
  const char hex[] = "0123456789ABCDEF";
  String out;

  for (size_t i = 0; i < src.length(); ++i) {
    unsigned char c = (unsigned char)src[i];

    if ((c >= 'A' && c <= 'Z') ||
        (c >= 'a' && c <= 'z') ||
        (c >= '0' && c <= '9') ||
        c == '-' || c == '_' || c == '.' || c == '~')
      out += char(c);
    else {
      out += '%';
      out += hex[(c >> 4) & 0x0F];
      out += hex[c & 0x0F];
    }
  }
  return out;
}

bool httpsGet(const String &url, String &response) {
  if (WiFi.status() != WL_CONNECTED) return false;

  WiFiClientSecure client;

  client.setInsecure();

  HTTPClient http;
  http.setConnectTimeout(4000);
  http.setTimeout(5000);
  if (!http.begin(client, url)) return false;

  int status = http.GET();

  if (status == HTTP_CODE_OK)
    response = http.getString();

  http.end();
  return status == HTTP_CODE_OK;
}

String weatherText(int code) {

  switch (code) {
    case 0: return "Bezchmurnie";
    case 1: return "Prawie bezchmurnie";
    case 2: return "Częściowe zachmurzenie";
    case 3: return "Pochmurno";
    case 45: return "Mgła";
    case 48: return "Mgła osadzająca szadź";
    case 51: return "Lekka mżawka";
    case 53: return "Mżawka";
    case 55: return "Gęsta mżawka";
    case 56: case 57: return "Marznąca mżawka";
    case 61: return "Lekki deszcz";
    case 63: return "Deszcz";
    case 65: return "Silny deszcz";
    case 66: case 67: return "Marznący deszcz";
    case 71: return "Lekki śnieg";
    case 73: return "Śnieg";
    case 75: return "Silny śnieg";
    case 77: return "Śnieg ziarnisty";
    case 80: case 81: return "Przelotny deszcz";
    case 82: return "Ulewny deszcz";
    case 85: case 86: return "Przelotny śnieg";
    case 95: return "Burza";
    case 97: return "Silna burza";
    case 96: case 99: return "Burza z gradem";
    default: return "Brak opisu";
  }
}

String weatherUpdateTime() {
  if (!weatherHasUpdate) return "--:--";

  if (lastWeatherUpdatedAt < 1704067200) {
    const time_t now = time(nullptr);
    if (now >= 1704067200)
      lastWeatherUpdatedAt = now - uint32_t(millis()-lastWeatherUpdatedMs)/1000;
  }
  if (lastWeatherUpdatedAt < 1704067200) return "--:--";
  struct tm updated;
  localtime_r(&lastWeatherUpdatedAt, &updated);
  char text[6];
  strftime(text, sizeof(text), "%H:%M", &updated);
  return String(text);
}

struct WeatherRequest {
  char requested[96];
  bool saveCity;
  uint32_t generation;
};
struct WeatherResult {
  char name[96];
  float temperature, humidity, wind;
  int code;
  bool ok, saveCity, isDay;
  uint32_t generation;
};

QueueHandle_t weatherRequests = nullptr, weatherResults = nullptr;
bool weatherBusy = false;
uint32_t weatherGeneration = 0;
String weatherMessage;

bool fetchWeatherJob(const WeatherRequest &job, WeatherResult &result);

bool fetchWeatherJob(const WeatherRequest &job, WeatherResult &result) {
  String response;
  const String geoUrl = "https://geocoding-api.open-meteo.com/v1/search?name=" +
      urlEncode(String(job.requested)) + "&count=1&language=pl&format=json";
  if (!httpsGet(geoUrl, response)) return false;
  double lat=0, lon=0;
  {
    JsonDocument geo;
    if (deserializeJson(geo, response)) return false;
    JsonArray found = geo["results"].as<JsonArray>();
    if (found.isNull() || found.size() == 0) return false;
    lat = found[0]["latitude"].as<double>();
    lon = found[0]["longitude"].as<double>();
    String name = found[0]["name"].as<String>();
    if (!name.length()) name = job.requested;
    snprintf(result.name, sizeof(result.name), "%s", name.c_str());
  }
  const String url = "https://api.open-meteo.com/v1/forecast?latitude=" +
      String(lat, 5) + "&longitude=" + String(lon, 5) +
      "&current=temperature_2m,relative_humidity_2m,wind_speed_10m,weather_code,is_day" +
      "&timezone=Europe%2FWarsaw";
  if (!httpsGet(url, response)) return false;
  JsonDocument doc;
  if (deserializeJson(doc, response)) return false;
  JsonObject c = doc["current"].as<JsonObject>();
  if (c.isNull() || !c["temperature_2m"].is<float>() ||
      !c["weather_code"].is<int>()) return false;
  result.temperature = c["temperature_2m"].as<float>();
  if (!isfinite(result.temperature)) return false;
  result.humidity = c["relative_humidity_2m"].as<float>();
  result.wind = c["wind_speed_10m"].as<float>();
  result.code = c["weather_code"].as<int>();
  result.isDay = c["is_day"].isNull() || c["is_day"].as<int>() == 1;
  return true;
}

void weatherWorker(void *) {
  WeatherRequest job;
  for (;;) {
    if (xQueueReceive(weatherRequests, &job, portMAX_DELAY) != pdTRUE) continue;
    WeatherResult result = {};
    result.saveCity = job.saveCity;
    result.generation = job.generation;
    result.ok = fetchWeatherJob(job, result);
    xQueueOverwrite(weatherResults, &result);
  }
}

void initWeatherWorker() {
  weatherRequests = xQueueCreate(1, sizeof(WeatherRequest));
  weatherResults = xQueueCreate(1, sizeof(WeatherResult));
  if (!weatherRequests || !weatherResults ||
      xTaskCreate(weatherWorker, "pogoda", 12288, nullptr, 1, nullptr) != pdPASS) {
    if (weatherRequests) vQueueDelete(weatherRequests);
    if (weatherResults) vQueueDelete(weatherResults);
    weatherRequests = weatherResults = nullptr;
    weatherMessage = "Za mało pamięci na pobieranie pogody.";
  }
}

bool requestWeather(const String &requested, bool saveCity) {
  if (weatherBusy || !weatherRequests || WiFi.status() != WL_CONNECTED) return false;
  WeatherRequest job = {};
  snprintf(job.requested, sizeof(job.requested), "%s", requested.c_str());
  job.saveCity = saveCity;
  job.generation = weatherGeneration;
  if (xQueueSend(weatherRequests, &job, 0) != pdTRUE) return false;
  weatherBusy = true;
  weatherMessage = "Pobieranie pogody dla: " + requested;
  lastWeatherTry = millis();
  return true;
}

void finishWeather() {
  WeatherResult result;
  if (!weatherResults || xQueueReceive(weatherResults, &result, 0) != pdTRUE) return;
  weatherBusy = false;
  if (result.generation != weatherGeneration || WiFi.status() != WL_CONNECTED) return;
  if (result.ok) {
    outTemp = result.temperature;
    outHumidity = result.humidity;
    outWind = result.wind;
    outCode = result.code;
    outIsDay = result.isDay;
    weatherDescription = weatherText(outCode);
    weatherOK = true;
    weatherHasUpdate = true;
    lastWeatherUpdatedMs = millis();
    const time_t updatedAt = time(nullptr);
    lastWeatherUpdatedAt = updatedAt >= 1704067200 ? updatedAt : 0;
    if (result.saveCity) {
      city = result.name;
      settings.putString("city", city);
    }
    weatherMessage = "Pogoda zaktualizowana.";
  } else {
    if (!result.saveCity) weatherOK = false;
    weatherMessage = "Nie pobrano pogody. Sprawdź nazwę miejscowości i dostęp do internetu.";
  }
}

String readable(float value, uint8_t decimals, const String &unit) {
  return isfinite(value)
      ? String(value, (unsigned int)decimals) + unit
      : "--";
}

String asciiPL(String s) {
  s.replace("ą", "a"); s.replace("ć", "c"); s.replace("ę", "e");
  s.replace("ł", "l"); s.replace("ń", "n"); s.replace("ó", "o");
  s.replace("ś", "s"); s.replace("ź", "z"); s.replace("ż", "z");
  s.replace("Ą", "A"); s.replace("Ć", "C"); s.replace("Ę", "E");
  s.replace("Ł", "L"); s.replace("Ń", "N"); s.replace("Ó", "O");
  s.replace("Ś", "S"); s.replace("Ź", "Z"); s.replace("Ż", "Z");
  return s;
}

struct TouchPoint { float x, y; };
struct TouchTransform {
  float a, b, c, d, e, f;
  TouchPoint apply(float x, float y) const {
    return {a*x + b*y + c, d*x + e*y + f};
  }
  bool valid() const {
    return isfinite(a) && isfinite(b) && isfinite(c) &&
           isfinite(d) && isfinite(e) && isfinite(f) &&
           fabsf(a*e - b*d) > 0.00001f &&
           fabsf(a) < 3 && fabsf(b) < 3 &&
           fabsf(d) < 3 && fabsf(e) < 3;
  }
};

inline bool solveTouchCalibration(const TouchPoint raw[4], TouchTransform &out);

inline bool solveTouchCalibration(const TouchPoint raw[4], TouchTransform &out) {
  const float rx1 = raw[1].x - raw[0].x;
  const float ry1 = raw[1].y - raw[0].y;
  const float rx2 = raw[2].x - raw[0].x;
  const float ry2 = raw[2].y - raw[0].y;
  const float det = rx1*ry2 - rx2*ry1;
  if (fabsf(det) < 100000.0f) return false;

  out.a = 432.0f * ry2 / det;
  out.b = -432.0f * rx2 / det;
  out.d = -272.0f * ry1 / det;
  out.e = 272.0f * rx1 / det;
  out.c = 24.0f - out.a*raw[0].x - out.b*raw[0].y;
  out.f = 24.0f - out.d*raw[0].x - out.e*raw[0].y;
  if (!out.valid()) return false;
  const TouchPoint check = out.apply(raw[3].x, raw[3].y);
  return fabsf(check.x - 456.0f) <= 35.0f &&
         fabsf(check.y - 296.0f) <= 35.0f;
}

enum class TouchAction : uint8_t { None, Next, Previous, Weather, Energy, ToggleEco };

class TouchNavigator {
 public:
  void reset() { active = false; }
  TouchAction update(bool down, int x, int y, uint32_t now) {
    if (down) {
      if (!active) {
        active = true;
        startX = x; startY = y; started = now;
      }
      lastX = x; lastY = y; lastSeen = now;
      return TouchAction::None;
    }

    if (!active || uint32_t(now - lastSeen) < 90) return TouchAction::None;
    active = false;
    const int dx = lastX-startX, dy = lastY-startY;
    const int ax = dx < 0 ? -dx : dx;
    const int ay = dy < 0 ? -dy : dy;
    const uint32_t duration = uint32_t(lastSeen-started);
    if (duration <= 1800 && ax >= 70 && ax*10 > ay*14 && ay < 110)
      return dx < 0 ? TouchAction::Next : TouchAction::Previous;
    if (duration <= 700 && ax <= 20 && ay <= 20 &&
        startY >= 290 && lastY >= 290 && startX/160 == lastX/160) {
      if (lastX < 160) return TouchAction::Weather;
      if (lastX < 320) return TouchAction::Energy;
      return TouchAction::ToggleEco;
    }
    return TouchAction::None;
  }
 private:
  bool active = false;
  int startX=0, startY=0, lastX=0, lastY=0;
  uint32_t started=0, lastSeen=0;
};

static const uint16_t UI_BG = 0xE73B;
static const uint16_t UI_PANEL = UI_BG;
static const uint16_t UI_INK = 0x2123;
static const uint16_t UI_ACCENT = 0x4B06;
static const uint16_t UI_MUTED = 0x634A;
static const uint16_t UI_LINE = 0xB5D4;
static const uint16_t UI_GOOD = UI_ACCENT;
static const uint16_t UI_BAD = 0xA9E5;

TFT_eSprite uiBuffer(&tft);
bool uiBufferOK = false;
bool uiFrameDirty = true;
String uiCache[40];

TouchTransform touchTransform = {};
TouchNavigator touchNavigator;
bool touchReady = false;
bool touchCalibrating = false;
bool calibrationPendingRelease = false;
uint8_t calibrationPoint = 0, calibrationSamples = 0;
float calibrationSumX = 0, calibrationSumY = 0;
TouchPoint calibrationRaw[4] = {};
uint32_t calibrationDeadline = 0, lastTouchPoll = 0;
uint32_t calibrationReleaseAt = 0;
String touchMessage;

void clearUICache() {
  for (String &entry : uiCache) entry = "";
}

String uiNumber(float value, uint8_t decimals) {
  if (!isfinite(value)) return "--";
  String s(value, (unsigned int)decimals);
  s.replace('.', ',');
  return s;
}

String uiFit(String text, int width, uint8_t font);
String uiFit(String text, int width, uint8_t font = 2) {
  text = asciiPL(text);
  if (tft.textWidth(text, font) <= width) return text;
  while (text.length() && tft.textWidth(text + "...", font) > width)
    text.remove(text.length()-1);
  return text + "...";
}

void uiField(uint8_t slot, int x, int y, int w, int h, const String &text,
             uint8_t font, uint16_t fg, uint16_t bg, uint8_t align);
void uiField(uint8_t slot, int x, int y, int w, int h, const String &text,
             uint8_t font, uint16_t fg, uint16_t bg, uint8_t align = 0) {
  if (slot >= 40 || uiCache[slot] == text) return;
  uiCache[slot] = text;
  TFT_eSPI *canvas = uiBufferOK ? static_cast<TFT_eSPI *>(&uiBuffer) : &tft;
  const int ox = uiBufferOK ? 0 : x, oy = uiBufferOK ? 0 : y;
  canvas->setTextSize(1);
  canvas->setTextDatum(TL_DATUM);
  if (canvas->textWidth(text, font) > w && font == 6) font = 4;
  if (canvas->textWidth(text, font) > w && font == 4) font = 2;
  canvas->fillRect(ox, oy, w, h, bg);
  canvas->setTextColor(fg, bg);
  const int tw = canvas->textWidth(text, font);
  const int tx = align == 1 ? w-tw : (align == 2 ? (w-tw)/2 : 0);
  const int ty = (h-canvas->fontHeight(font))/2;
  canvas->drawString(text, ox + (tx > 0 ? tx : 0), oy + (ty > 0 ? ty : 0), font);
  if (uiBufferOK) uiBuffer.pushSprite(x, y, 0, 0, w, h);
}

void uiTemperature(uint8_t slot, int x, int y, int w, int h, float value, uint8_t font, uint8_t scale);
void uiTemperature(uint8_t slot, int x, int y, int w, int h, float value, uint8_t font, uint8_t scale = 1) {
  const String text = uiNumber(value, 1);
  if (uiCache[slot] == text) return;
  uiCache[slot] = text;
  TFT_eSPI *canvas = uiBufferOK ? static_cast<TFT_eSPI *>(&uiBuffer) : &tft;
  const int ox = uiBufferOK ? 0 : x, oy = uiBufferOK ? 0 : y;
  canvas->setTextSize(1);
  canvas->setTextDatum(TL_DATUM);
  uint8_t unitFont = scale > 1 || font == 6 ? 4 : 2;
  uint8_t unitScale = scale > 1 ? scale-1 : 1;
  canvas->setTextSize(unitScale);
  const int unitWidth = canvas->textWidth("C", unitFont);
  canvas->setTextSize(scale);
  if (canvas->textWidth(text, font) + unitWidth + 15*unitScale > w) {
    font = 2;
    unitFont = 2;
    scale = 1;
    unitScale = 1;
    canvas->setTextSize(scale);
  }
  canvas->fillRect(ox, oy, w, h, UI_PANEL);
  canvas->setTextColor(UI_INK, UI_PANEL);
  const int nw = canvas->textWidth(text, font);
  const int numberHeight = canvas->fontHeight(font);
  canvas->setTextSize(unitScale);
  const int fullWidth = nw + canvas->textWidth("C", unitFont) + 15*unitScale;
  const int left = (w-fullWidth)/2;
  canvas->setTextSize(scale);
  canvas->drawString(text, ox+left, oy+(h-numberHeight)/2, font);
  canvas->setTextSize(unitScale);
  const int unitY = oy+(h-canvas->fontHeight(unitFont))/2;
  canvas->drawCircle(ox+left+nw+7*unitScale, unitY+4*unitScale, 2*unitScale, UI_INK);
  canvas->drawString("C", ox+left+nw+13*unitScale, unitY, unitFont);
  canvas->setTextSize(1);
  if (uiBufferOK) uiBuffer.pushSprite(x, y, 0, 0, w, h);
}

void updatePowerButton() {
  const String key = ecoMode ? "eco" : "normal";
  if (uiCache[34] == key) return;
  uiCache[34] = key;
  const uint16_t bg = ecoMode ? UI_ACCENT : UI_BG;
  tft.fillRoundRect(333, 294, 135, 24, 3, bg);
  tft.drawRoundRect(333, 294, 135, 24, 3, UI_ACCENT);
  tft.setTextColor(ecoMode ? 0xFFFF : UI_ACCENT, bg);
  tft.drawCentreString(ecoMode ? "ECO: WL." : "ECO: WYL.", 400, 298, 2);
}

void drawNavigation() {
  tft.fillRect(0, 290, 480, 30, UI_BG);
  tft.drawFastHLine(12, 290, 456, UI_ACCENT);
  tft.drawFastHLine(currentPage == 0 ? 43 : 203, 316, 74, UI_ACCENT);
  tft.drawFastHLine(currentPage == 0 ? 43 : 203, 317, 74, UI_ACCENT);
  tft.setTextColor(currentPage == 0 ? UI_INK : UI_MUTED, UI_BG);
  tft.drawCentreString("Pogoda", 80, 297, 2);
  tft.setTextColor(currentPage == 1 ? UI_INK : UI_MUTED, UI_BG);
  tft.drawCentreString("Energia", 240, 297, 2);
}

void drawWeatherFrame() {
  tft.setTextColor(UI_INK, UI_BG);
  tft.drawCentreString("W pomieszczeniu", 240, 65, 2);
  tft.drawFastHLine(12, 166, 456, UI_ACCENT);
  tft.drawCentreString("Wilgotnosc", 126, 173, 2);
  tft.drawCentreString("Cisnienie", 354, 173, 2);
  tft.drawFastVLine(240, 178, 40, UI_ACCENT);
  tft.drawFastHLine(12, 226, 456, UI_ACCENT);
  tft.drawFastVLine(164, 236, 47, UI_ACCENT);
  tft.drawCentreString("Akumulator", 87, 232, 2);

  tft.drawRoundRect(18, 257, 49, 22, 3, UI_INK);
  tft.fillRect(67, 264, 3, 8, UI_INK);
}

void drawEnergyFrame() {
  tft.setTextColor(UI_INK, UI_BG);
  tft.drawCentreString("Pomiary energii", 240, 65, 2);
  tft.setTextColor(UI_MUTED, UI_BG);
  tft.drawString("Odbiornik / tor", 16, 88, 2);
  tft.drawCentreString("V", 226, 88, 2);
  tft.drawCentreString("mA", 324, 88, 2);
  tft.drawCentreString("mW", 424, 88, 2);
  tft.drawFastHLine(12, 106, 456, UI_ACCENT);
  const char *labels[6] = {"ESP32", "Ekran", "BME280", "Wejscie USB", "Akumulator", "Przetwornica"};
  for (int row=0; row<6; ++row) {
    const int y=108+row*29;
    tft.setTextColor(UI_INK, UI_BG);
    tft.drawString(labels[row], 16, y+6, 2);
    if (row < 5) tft.drawFastHLine(12, y+28, 456, row == 2 ? UI_ACCENT : UI_LINE);
  }
}

void drawFrame() {

  tft.fillScreen(UI_BG);
  tft.setTextSize(1);
  tft.setTextDatum(TL_DATUM);
  tft.drawFastHLine(12, 56, 456, UI_ACCENT);
  if (currentPage == 0) drawWeatherFrame();
  else drawEnergyFrame();
  drawNavigation();
  clearUICache();
  uiFrameDirty = false;
}

void updateHeader() {
  const bool connected = WiFi.status() == WL_CONNECTED;
  const String label = connected ? "Wi-Fi: " + WiFi.SSID() : "Wi-Fi: brak polaczenia";
  uiField(0, 12, 31, 456, 20, uiFit(label, 454), 2,
          connected ? UI_ACCENT : UI_MUTED, UI_BG);
  const time_t epoch = time(nullptr);
  String timeText = "--:--", dateText = "--.--.----";
  if (epoch >= 1704067200) {
    struct tm now;
    localtime_r(&epoch, &now);
    char b[24];
    strftime(b, sizeof(b), ecoMode ? "%H:%M" : "%H:%M:%S", &now); timeText = b;
    strftime(b, sizeof(b), "%d.%m.%Y", &now); dateText = b;
  }
  uiField(1, 282, 1, 186, 29, timeText, 4, UI_INK, UI_BG, 1);
  uiField(2, 12, 5, 240, 24, dateText, 2, UI_INK, UI_BG);
  updatePowerButton();
}

void updateBatteryBar() {
  const String key = isfinite(batterySOC) ? String((int)lroundf(batterySOC)) : "--";
  if (uiCache[8] == key) return;
  uiCache[8] = key;
  TFT_eSPI *canvas = uiBufferOK ? static_cast<TFT_eSPI *>(&uiBuffer) : &tft;
  const int ox = uiBufferOK ? 0 : 22, oy = uiBufferOK ? 0 : 261;
  canvas->fillRect(ox, oy, 41, 14, UI_PANEL);
  if (isfinite(batterySOC)) {
    const int length = constrain((int)lroundf(batterySOC*0.41f), 0, 41);
    canvas->fillRect(ox, oy, length, 14, batterySOC < 20 ? UI_BAD : UI_ACCENT);
  }
  if (uiBufferOK) uiBuffer.pushSprite(22, 261, 0, 0, 41, 14);
}

void drawWeatherSun(TFT_eSPI &canvas, int cx, int cy, int radius) {
  canvas.fillCircle(cx, cy, radius, UI_ACCENT);
  const int nearRay = radius+3, farRay = radius+6;
  canvas.drawLine(cx, cy-nearRay, cx, cy-farRay, UI_INK);
  canvas.drawLine(cx, cy+nearRay, cx, cy+farRay, UI_INK);
  canvas.drawLine(cx-nearRay, cy, cx-farRay, cy, UI_INK);
  canvas.drawLine(cx+nearRay, cy, cx+farRay, cy, UI_INK);
  const int a = radius, b = radius+3;
  canvas.drawLine(cx-a, cy-a, cx-b, cy-b, UI_INK);
  canvas.drawLine(cx+a, cy-a, cx+b, cy-b, UI_INK);
  canvas.drawLine(cx-a, cy+a, cx-b, cy+b, UI_INK);
  canvas.drawLine(cx+a, cy+a, cx+b, cy+b, UI_INK);
}

void drawWeatherMoon(TFT_eSPI &canvas, int cx, int cy, int radius) {
  canvas.fillCircle(cx, cy, radius, UI_ACCENT);
  canvas.fillCircle(cx+radius/2, cy-radius/3, radius-1, UI_PANEL);
}

void drawWeatherCloud(TFT_eSPI &canvas, int x, int y) {
  canvas.fillCircle(x+11, y+13, 7, UI_INK);
  canvas.fillCircle(x+22, y+9, 10, UI_INK);
  canvas.fillCircle(x+34, y+14, 8, UI_INK);
  canvas.fillRect(x+10, y+13, 25, 10, UI_INK);
  canvas.fillCircle(x+11, y+13, 5, UI_LINE);
  canvas.fillCircle(x+22, y+10, 8, UI_LINE);
  canvas.fillCircle(x+34, y+14, 6, UI_LINE);
  canvas.fillRect(x+10, y+14, 25, 7, UI_LINE);
}

void drawWeatherSnowflake(TFT_eSPI &canvas, int cx, int cy) {
  canvas.drawLine(cx-3, cy, cx+3, cy, UI_ACCENT);
  canvas.drawLine(cx, cy-3, cx, cy+3, UI_ACCENT);
  canvas.drawLine(cx-2, cy-2, cx+2, cy+2, UI_ACCENT);
  canvas.drawLine(cx-2, cy+2, cx+2, cy-2, UI_ACCENT);
}

void updateWeatherIcon() {
  const String key = weatherOK ? String(outCode)+(outIsDay ? ":day" : ":night") : "--";
  if (uiCache[13] == key) return;
  uiCache[13] = key;
  const int x = 174, y = 250, w = 48, h = 36;
  TFT_eSPI &canvas = uiBufferOK ? static_cast<TFT_eSPI &>(uiBuffer) : tft;
  const int ox = uiBufferOK ? 0 : x, oy = uiBufferOK ? 0 : y;
  canvas.fillRect(ox, oy, w, h, UI_PANEL);
  const int code = weatherOK ? outCode : -1;
  if (code == 0) {
    if (outIsDay) drawWeatherSun(canvas, ox+23, oy+17, 8);
    else {
      drawWeatherMoon(canvas, ox+22, oy+17, 11);
      canvas.drawLine(ox+38, oy+5, ox+38, oy+11, UI_INK);
      canvas.drawLine(ox+35, oy+8, ox+41, oy+8, UI_INK);
    }
  } else if (code == 1 || code == 2) {
    if (outIsDay) drawWeatherSun(canvas, ox+14, oy+11, 5);
    else drawWeatherMoon(canvas, ox+14, oy+11, 8);
    drawWeatherCloud(canvas, ox+3, oy+8);
  } else if (code == 3) {
    drawWeatherCloud(canvas, ox+2, oy+4);
  } else if (code == 45 || code == 48) {
    drawWeatherCloud(canvas, ox+2, oy+1);
    canvas.drawFastHLine(ox+4, oy+27, 38, UI_ACCENT);
    canvas.drawFastHLine(ox+9, oy+32, 30, UI_ACCENT);
  } else if ((code >= 51 && code <= 67) || (code >= 80 && code <= 82)) {
    drawWeatherCloud(canvas, ox+2, oy+1);
    if (code == 51 || code == 53 || code == 55 || code == 56 || code == 57) {
      canvas.fillCircle(ox+13, oy+29, 1, UI_ACCENT);
      canvas.fillCircle(ox+25, oy+32, 1, UI_ACCENT);
      canvas.fillCircle(ox+37, oy+29, 1, UI_ACCENT);
    } else {
      canvas.drawLine(ox+15, oy+27, ox+12, oy+33, UI_ACCENT);
      canvas.drawLine(ox+27, oy+27, ox+24, oy+33, UI_ACCENT);
      canvas.drawLine(ox+39, oy+27, ox+36, oy+33, UI_ACCENT);
    }
    if (code == 56 || code == 57 || code == 66 || code == 67)
      canvas.drawFastHLine(ox+9, oy+35, 30, UI_INK);
  } else if (code == 71 || code == 73 || code == 75 || code == 77 || code == 85 || code == 86) {
    drawWeatherCloud(canvas, ox+2, oy+1);
    drawWeatherSnowflake(canvas, ox+14, oy+31);
    drawWeatherSnowflake(canvas, ox+34, oy+31);
  } else if (code == 95 || code == 96 || code == 97 || code == 99) {
    drawWeatherCloud(canvas, ox+2, oy+1);
    canvas.fillTriangle(ox+26, oy+23, ox+19, oy+30, ox+27, oy+30, UI_ACCENT);
    canvas.fillTriangle(ox+24, oy+28, ox+31, oy+28, ox+21, oy+35, UI_ACCENT);
    if (code == 96 || code == 99) {
      canvas.fillCircle(ox+10, oy+31, 2, UI_INK);
      canvas.fillCircle(ox+39, oy+31, 2, UI_INK);
    }
  } else {
    canvas.setTextSize(1);
    canvas.setTextDatum(TL_DATUM);
    canvas.setTextColor(UI_MUTED, UI_PANEL);
    canvas.drawString("?", ox+17, oy+5, 4);
  }
  if (uiBufferOK) uiBuffer.pushSprite(x, y, 0, 0, w, h);
}

void updateWeatherTimestamp() {
  const String prefix = !weatherOK && weatherHasUpdate ? "Ostatnia: " : "Aktualizacja: ";
  uiField(9, 324, 232, 144, 17, prefix+weatherUpdateTime(), 1, UI_MUTED, UI_PANEL, 1);
}

void updateWeatherDescription() {
  String text = weatherOK ? asciiPL(weatherDescription) :
      (weatherBusy ? "Pobieranie pogody" :
      (WiFi.status() == WL_CONNECTED ? "Brak danych" : "Brak sieci"));
  String first = text, second;
  const int width = 126;
  tft.setTextSize(1);
  if (tft.textWidth(text, 2) > width) {
    int split = -1;
    for (unsigned int i=1; i<text.length(); ++i) {
      if (text[i] == ' ' && tft.textWidth(text.substring(0, i), 2) <= width) split = i;
    }
    if (split > 0) {
      first = text.substring(0, split);
      second = text.substring(split+1);
    } else first = uiFit(text, width, 2);
  }
  uiField(12, 342, 251, width, 17, first, 2, UI_INK, UI_PANEL, 2);
  uiField(35, 342, 268, width, 17, uiFit(second, width, 2), 2, UI_INK, UI_PANEL, 2);
}

void updateWeatherValues() {

  uiTemperature(3, 12, 81, 456, 84, inTemp, 4, 3);
  uiField(4, 20, 191, 210, 31, uiNumber(inHumidity, 1)+" %", 4, UI_INK, UI_PANEL, 2);
  uiField(5, 250, 191, 210, 31, uiNumber(inPressure, 1)+" hPa", 4, UI_INK, UI_PANEL, 2);
  uiField(6, 77, 276, 80, 12, uiNumber(batteryV, 2)+" V", 1, UI_INK, UI_PANEL, 2);
  uiField(7, 77, 249, 80, 27, uiNumber(batterySOC, 0)+" %", 4, UI_INK, UI_PANEL, 2);
  updateBatteryBar();
  uiField(10, 174, 232, 146, 18, uiFit(city, 144), 2, UI_INK, UI_PANEL);
  uiTemperature(11, 225, 251, 112, 34, weatherOK ? outTemp : NAN, 4);
  updateWeatherIcon();
  updateWeatherDescription();
  updateWeatherTimestamp();
}

void updateEnergyValues() {
  for (int row=0; row<6; ++row) {
    const INAChannel &c = ina[row/3][row%3];
    const int y = 110+row*29;
    uiField(14+row*3, 184, y, 83, 24, c.ok ? uiNumber(c.voltage, 2) : "--", 2, UI_INK, UI_PANEL, 1);
    uiField(15+row*3, 278, y, 86, 24, c.ok ? uiNumber(c.current, 1) : "--", 2, UI_INK, UI_PANEL, 1);
    uiField(16+row*3, 376, y, 84, 24, c.ok ? uiNumber(c.power, 1) : "--", 2, UI_INK, UI_PANEL, 1);
  }
}

void renderScreen() {
  if (touchCalibrating) return;
  if (uiFrameDirty) drawFrame();
  updateHeader();
  if (currentPage == 0) updateWeatherValues();
  else updateEnergyValues();
}

void initUIBuffer() {
  uiBuffer.setColorDepth(16);
  uiBufferOK = uiBuffer.createSprite(464, 88) != nullptr;
  if (!uiBufferOK) Serial.println("Brak bufora grafiki: odswiezanie ograniczone do pol wartosci.");
}

void setPowerMode(bool eco) {
  if (ecoMode == eco) return;
  ecoMode = eco;
  settings.putBool("eco", ecoMode);
  configureBmeForMode();
  configureInaForMode();
  applyCpuPowerMode();
  apShutdownCountdown = false;
  networkAttempted = false;
  appliedWifiSleep = -1;
  applyBacklight();

  samplePending = false;
  lastMeasure = millis()-measureIntervalMs();
  if (!touchCalibrating) updateHeader();
}

void drawCalibrationPoint() {
  tft.fillScreen(UI_BG);
  tft.setTextColor(UI_INK, UI_BG);
  tft.drawCentreString("KALIBRACJA DOTYKU", 240, 93, 4);
  tft.drawCentreString("Dotknij i przytrzymaj jasny punkt.", 240, 140, 2);
  tft.drawCentreString("Potem oderwij palec.", 240, 165, 2);
  tft.setTextColor(UI_ACCENT, UI_BG);
  tft.drawCentreString(String(calibrationPoint+1)+" / 4", 240, 205, 4);
  const int x = calibrationPoint%2 ? 456 : 24;
  const int y = calibrationPoint>=2 ? 296 : 24;
  tft.drawCircle(x, y, 13, UI_ACCENT);
  tft.drawCircle(x, y, 12, UI_ACCENT);
  tft.drawFastHLine(x-8, y, 17, UI_INK);
  tft.drawFastVLine(x, y-8, 17, UI_INK);
}

void startTouchCalibration() {
  touchCalibrating = true;
  touchReady = false;
  calibrationPoint = 0;
  calibrationSamples = 0;
  calibrationSumX = calibrationSumY = 0;
  calibrationPendingRelease = false;
  calibrationReleaseAt = 0;
  calibrationDeadline = millis();
  touchNavigator.reset();
  touchMessage = "Dotknij kolejno czterech punktow na ekranie.";
  drawCalibrationPoint();
}

void initTouchUI() {
  if (settings.getBytesLength("touchAffine2") == sizeof(touchTransform)) {
    settings.getBytes("touchAffine2", &touchTransform, sizeof(touchTransform));
    touchReady = touchTransform.valid();
  }
  if (!touchReady) startTouchCalibration();
}

bool readRawTouch(uint16_t &x, uint16_t &y, uint16_t threshold) {
  if (tft.getTouchRawZ() < threshold) return false;
  tft.getTouchRaw(&x, &y);
  return x > 20 && x < 4075 && y > 20 && y < 4075;
}

void pollCalibration(bool down, uint16_t x, uint16_t y, uint32_t now) {
  if (uint32_t(now-calibrationDeadline) > 45000) {
    touchCalibrating = false;
    touchMessage = "Kalibracja przerwana. Wyslij C w monitorze portu szeregowego, aby powtorzyc.";
    Serial.println(touchMessage);
    uiFrameDirty = true;
    renderScreen();
    return;
  }
  if (calibrationPendingRelease) {
    if (down) { calibrationReleaseAt = 0; return; }
    if (!calibrationReleaseAt) calibrationReleaseAt = now;
    if (uint32_t(now-calibrationReleaseAt) < 140) return;
    calibrationPendingRelease = false;
    calibrationSamples = 0;
    calibrationSumX = calibrationSumY = 0;
    calibrationReleaseAt = 0;
    if (++calibrationPoint < 4) {
      calibrationDeadline = now;
      drawCalibrationPoint();
      return;
    }
    if (solveTouchCalibration(calibrationRaw, touchTransform)) {
      settings.putBytes("touchAffine2", &touchTransform, sizeof(touchTransform));
      touchReady = true;
      touchMessage = "Dotyk skalibrowany.";
      touchCalibrating = false;
      uiFrameDirty = true;
      renderScreen();
    } else {
      touchMessage = "Powtorz kalibracje: dotykaj srodka kazdego punktu.";
      Serial.println(touchMessage);
      startTouchCalibration();
    }
    return;
  }
  if (!down) {
    calibrationSamples = 0; calibrationSumX = calibrationSumY = 0;
    return;
  }
  if (calibrationSamples && (fabsf(x-calibrationSumX/calibrationSamples)>65 ||
                            fabsf(y-calibrationSumY/calibrationSamples)>65)) {
    calibrationSamples = 0; calibrationSumX = calibrationSumY = 0;
  }
  calibrationSumX += x; calibrationSumY += y;
  if (++calibrationSamples >= 8) {
    calibrationRaw[calibrationPoint] = {calibrationSumX/calibrationSamples,
                                       calibrationSumY/calibrationSamples};
    calibrationPendingRelease = true;
  }
}

void handleTouchUI() {
  const uint32_t now = millis();
  if (uint32_t(now-lastTouchPoll) < 18) return;
  lastTouchPoll = now;
  uint16_t rx=0, ry=0;
  const bool down = readRawTouch(rx, ry, touchCalibrating ? 180 : 300);
  if (touchCalibrating) { pollCalibration(down, rx, ry, now); return; }
  if (!touchReady) return;
  TouchPoint p = touchTransform.apply(rx, ry);
  const bool onScreen = down && p.x >= -10 && p.x <= 490 && p.y >= -10 && p.y <= 330;
  const TouchAction action = touchNavigator.update(onScreen,
      constrain((int)lroundf(p.x), 0, 479), constrain((int)lroundf(p.y), 0, 319), now);
  if (action == TouchAction::ToggleEco) setPowerMode(!ecoMode);
  uint8_t next = currentPage;
  if (action == TouchAction::Next || action == TouchAction::Previous) next = 1-currentPage;
  if (action == TouchAction::Weather) next = 0;
  if (action == TouchAction::Energy) next = 1;
  if (next != currentPage) {
    currentPage = next;
    uiFrameDirty = true;
    renderScreen();
  }
}

void apiResponse() {
  JsonDocument doc;

  if (isfinite(inTemp))
    doc["temp"] = inTemp;
  else
    doc["temp"] = nullptr;

  if (isfinite(inHumidity))
    doc["hum"] = inHumidity;
  else
    doc["hum"] = nullptr;

  if (isfinite(inPressure))
    doc["pres"] = inPressure;
  else
    doc["pres"] = nullptr;

  if (ina[0][0].ok) {
    doc["voltage"] = ina[0][0].voltage;
    doc["current"] = ina[0][0].current;
    doc["power"] = ina[0][0].power;
  } else {
    doc["voltage"] = nullptr;
    doc["current"] = nullptr;
    doc["power"] = nullptr;
  }

  if (isfinite(batteryV))
    doc["batV"] = batteryV;
  else
    doc["batV"] = nullptr;

  if (isfinite(batterySOC))
    doc["soc"] = batterySOC;
  else
    doc["soc"] = nullptr;

  JsonArray channels = doc["ina"].to<JsonArray>();

  for (int d = 0; d < 2; d++) {
    for (int c = 0; c < 3; c++) {
      JsonObject entry = channels.add<JsonObject>();

      const char *labels[2][3] = {
        {"ESP32", "Ekran", "BME280"},
        {"Wejście USB", "Akumulator", "Przetwornica"}
      };

      entry["name"] = labels[d][c];

      if (ina[d][c].ok) {
        entry["v"] = ina[d][c].voltage;
        entry["i"] = ina[d][c].current;
        entry["p"] = ina[d][c].power;
      } else {
        entry["v"] = nullptr;
        entry["i"] = nullptr;
        entry["p"] = nullptr;
      }
    }
  }

  doc["online"] = WiFi.status() == WL_CONNECTED;

  doc["ssid"] = WiFi.status() == WL_CONNECTED ? WiFi.SSID() : String("");
  powerState(doc);
  doc["sampleAgeSeconds"] = uint32_t(millis()-lastMeasuredAt)/1000;
  doc["sampleSequence"] = measurementSequence;

  doc["city"] = city;
  doc["weatherOK"] = weatherOK;

  if (weatherOK) {
    doc["outTemp"] = outTemp;
    doc["outHum"] = outHumidity;
    doc["outWind"] = outWind;
  } else {
    doc["outTemp"] = nullptr;
    doc["outHum"] = nullptr;
    doc["outWind"] = nullptr;
  }

  doc["condition"] = weatherDescription;
  doc["code"] = outCode;
  doc["isDay"] = outIsDay;
  doc["weatherUpdatedTime"] = weatherUpdateTime();
  if (weatherHasUpdate) doc["weatherAgeSeconds"] = uint32_t(millis()-lastWeatherUpdatedMs)/1000;
  else doc["weatherAgeSeconds"] = nullptr;

  doc["clockReady"] = time(nullptr) >= 1704067200;
  doc["weatherBusy"] = weatherBusy;
  doc["weatherMessage"] = weatherMessage;
  doc["touchReady"] = touchReady;
  doc["touchMessage"] = touchMessage;

  String json;
  serializeJson(doc, json);

  server.sendHeader("Cache-Control", "no-store");
  server.send(
      200,
      "application/json; charset=utf-8",
      json);
}

void handlePowerMode() {
  const String mode = server.arg("mode");
  if (mode != "eco" && mode != "normal") {
    server.send(400, "text/plain; charset=utf-8", "Nieprawidłowy tryb.");
    return;
  }
  setPowerMode(mode == "eco");
  JsonDocument doc;
  powerState(doc);
  String json;
  serializeJson(doc, json);
  server.sendHeader("Cache-Control", "no-store");
  server.send(200, "application/json; charset=utf-8", json);
}

void handleCity() {
  if (WiFi.status() != WL_CONNECTED) {
    server.send(503, "text/plain; charset=utf-8", "Najpierw połącz stację z domowym Wi-Fi.");
    return;
  }
  String requested = server.arg("city");
  requested.trim();
  if (requested.length() < 2 || requested.length() > 70) {
    server.send(400, "text/plain; charset=utf-8", "Podaj nazwę miejscowości (2–70 znaków).");
    return;
  }
  if (!requestWeather(requested, true)) {
    server.send(409, "text/plain; charset=utf-8", "Trwa pobieranie pogody lub jest ono chwilowo niedostępne.");
    return;
  }
  server.send(202, "text/plain; charset=utf-8", "Pobieranie pogody dla: " + requested);
}

void handleWifi() {
  String ssid = server.arg("ssid");
  String pass = server.arg("password");

  ssid.trim();

  if (ssid.length() == 0 ||
      ssid.length() > 32 ||
      pass.length() > 64) {
    server.send(
        400,
        "text/plain; charset=utf-8",
        "Nieprawidłowa nazwa lub hasło sieci.");
    return;
  }

  homeSSID = ssid;
  homePass = pass;

  settings.putString("ssid", homeSSID);
  settings.putString("pass", homePass);

  server.send(
      200,
      "text/plain; charset=utf-8",
      "Zapisano. ESP32 próbuje połączyć się z domowym Wi-Fi. Sprawdź status za chwilę.");

  reconnectRequested = true;
}

void handlePhoneTime() {
  const String arg = server.arg("epoch");
  if (arg.length() != 10) {
    server.send(400, "text/plain; charset=utf-8", "Nieprawidłowy czas.");
    return;
  }
  for (size_t i=0; i<arg.length(); ++i) {
    if (arg[i] < '0' || arg[i] > '9') {
      server.send(400, "text/plain; charset=utf-8", "Nieprawidłowy czas.");
      return;
    }
  }
  const int64_t epoch = strtoll(arg.c_str(), nullptr, 10);
  if (epoch < 1704067200LL || epoch > 4102444800LL) {
    server.send(400, "text/plain; charset=utf-8", "Czas poza zakresem.");
    return;
  }
  struct timeval tv = {};
  tv.tv_sec = (time_t)epoch;
  settimeofday(&tv, nullptr);
  server.send(200, "text/plain; charset=utf-8", "Ustawiono czas stacji z telefonu.");
  if (!touchCalibrating) updateHeader();
}

void handleTouchCalibration() {
  server.send(200, "text/plain; charset=utf-8", "Dotknij kolejno czterech punktów na ekranie stacji.");
  startTouchCalibration();
}

#if !defined(CONFIG_IDF_TARGET_ESP32S3)
#error "Wybierz w Arduino IDE plytke ESP32-S3."
#endif
#if !defined(ILI9488_DRIVER) || !defined(TFT_CS) || !defined(TFT_RST) || !defined(TFT_DC) || !defined(TFT_MOSI) || !defined(TFT_SCLK) || !defined(TFT_MISO) || !defined(TOUCH_CS)
#error "Wczytano inna konfiguracje TFT_eSPI. Zachowaj dotychczasowy dzialajacy User_Setup.h."
#elif TFT_CS != 15 || TFT_RST != 16 || TFT_DC != 17 || TFT_MOSI != 11 || TFT_SCLK != 12 || TFT_MISO != 13 || TOUCH_CS != 7
#error "Piny TFT_eSPI nie odpowiadaja PCB. Zachowaj dotychczasowy dzialajacy User_Setup.h."
#endif
#if !defined(LOAD_GLCD) || !defined(LOAD_FONT2) || !defined(LOAD_FONT4) || !defined(LOAD_FONT6)
#error "Wlacz LOAD_GLCD, LOAD_FONT2, LOAD_FONT4 i LOAD_FONT6 w aktywnym User_Setup.h."
#endif

void initTFTPCB() {

  digitalWrite(7, HIGH);
  pinMode(7, OUTPUT);

  setup_t config = {};
  tft.getSetup(config);
  Serial.printf("TFT_eSPI %s, driver=0x%04X\n",
                config.version.c_str(), (unsigned int)config.tft_driver);
  Serial.printf("CS=%d RST=%d DC=%d MOSI=%d SCLK=%d MISO=%d\n",
                (int)config.pin_tft_cs, (int)config.pin_tft_rst,
                (int)config.pin_tft_dc, (int)config.pin_tft_mosi,
                (int)config.pin_tft_clk, (int)config.pin_tft_miso);

  const bool configOK = config.tft_driver == 0x9488 &&
      config.serial == 1 && config.pin_tft_cs == 15 &&
      config.pin_tft_rst == 16 && config.pin_tft_dc == 17 &&
      config.pin_tft_mosi == 11 && config.pin_tft_clk == 12 &&
      config.pin_tft_miso == 13 && config.pin_tch_cs == 7;

  if (!configOK) {
    for (;;) {
      Serial.println("BLAD KONFIGURACJI TFT_eSPI: podmien aktywny User_Setup.h i skompiluj ponownie.");
      delay(3000);
    }
  }

  Serial.println("Inicjalizacja TFT: CS15 RST16 DC17...");
  tft.init();
  tft.setRotation(1);
  Serial.println("Wyslano inicjalizacje TFT. Obraz ocen na ekranie.");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  normalCpuMHz = getCpuFrequencyMhz();

  initTFTPCB();
  initUIBuffer();
  setenv("TZ", "CET-1CEST,M3.5.0/2,M10.5.0/3", 1);
  tzset();
  tft.fillScreen(UI_BG);
  tft.setTextColor(UI_INK, UI_BG);
  tft.drawString("START STACJI...", 20, 30, 4);
  tft.drawString("Uruchamianie czujnikow", 20, 110, 2);

  Wire.begin(SDA_PIN, SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(25);

  bmeOK = bme.begin(0x76, &Wire) ||
          bme.begin(0x77, &Wire);

  inaOK[0] = checkINA(INA_ADDR[0]);
  inaOK[1] = checkINA(INA_ADDR[1]);
  initInaPowerControl();

  measure();

  Serial.printf(
      "BME280: %s, MAX17043: %s, INA U1: %s, INA U5: %s\n",
      bmeOK ? "OK" : "BRAK",
      maxOK ? "OK" : "BRAK",
      inaOK[0] ? "OK" : "BRAK",
      inaOK[1] ? "OK" : "BRAK");

  settings.begin("stacja", false);
  ecoMode = settings.getBool("eco", false);
  configureBmeForMode();
  configureInaForMode();
  applyCpuPowerMode();
  initBacklight();

  city = settings.getString("city", "Gdansk");
  homeSSID = settings.getString("ssid", "");
  homePass = settings.getString("pass", "");

  accessPointActive = WiFi.mode(WIFI_AP_STA) && WiFi.softAP(AP_NAME, AP_PASS);
  if (accessPointActive) localAPAddress = WiFi.softAPIP().toString();
  applyRadioPowerMode(false);

  if (homeSSID.length()) {
    WiFi.begin(homeSSID.c_str(), homePass.c_str());
    lastWifiTry = millis();
  }

  server.on("/", HTTP_GET, []() {
    server.sendHeader("Cache-Control", "no-store");
    server.send_P(
        200,
        "text/html; charset=utf-8",
        WEB_PAGE);
  });

  server.on("/api", HTTP_GET, apiResponse);
  server.on("/city", HTTP_POST, handleCity);
  server.on("/wifi", HTTP_POST, handleWifi);
  server.on("/mode", HTTP_POST, handlePowerMode);
  server.on("/time", HTTP_POST, handlePhoneTime);
  server.on("/touch/calibrate", HTTP_POST, handleTouchCalibration);

  server.onNotFound([]() {
    server.send(404, "text/plain", "Nie znaleziono");
  });

  server.begin();

  initWeatherWorker();
  currentPage = 0;
  initTouchUI();
  renderScreen();

  Serial.println("STACJA POGODOWA START");

  Serial.print("Strona lokalna: http://");
  Serial.println(WiFi.softAPIP());

  samplePending = false;
  lastMeasure = millis()-measureIntervalMs();
  Serial.printf("Tryb: %s, CPU: %u MHz, pomiary: %u s, pogoda: %u min\n",
      ecoMode ? "ECO" : "NORMALNY", (unsigned)getCpuFrequencyMhz(),
      (unsigned)(measureIntervalMs()/1000), (unsigned)(weatherIntervalMs()/60000));
}

void loop() {
  handleTouchUI();
  server.handleClient();
  if (weatherResults && uxQueueMessagesWaiting(weatherResults)) {
    finishWeather();
    renderScreen();
  }

  if (Serial.available()) {
    const char command = Serial.read();
    if (command == 'c' || command == 'C') startTouchCalibration();
  }

  if (reconnectRequested) {
    reconnectRequested = false;
    ++weatherGeneration;
    weatherOK = false;
    ntpReady = false;
    WiFi.disconnect();
    WiFi.begin(homeSSID.c_str(), homePass.c_str());
    lastWifiTry = millis();
    renderScreen();
  }

  const bool connected = WiFi.status() == WL_CONNECTED;
  if (connected != previousInternet) {
    previousInternet = connected;
    if (connected) {
      configTzTime("CET-1CEST,M3.5.0/2,M10.5.0/3", "pool.ntp.org", "time.google.com");
      ntpReady = true;
      lastWeatherTry = 0;
      Serial.print("Wi-Fi router IP: ");
      Serial.println(WiFi.localIP());
    } else {
      ++weatherGeneration;
      weatherOK = false;
    }
    renderScreen();
  }

  const unsigned long now = millis();
  serviceNetworkPowerMode(now, connected);
  if (!connected && homeSSID.length() && now-lastWifiTry > 45000UL) {
    WiFi.disconnect();
    WiFi.begin(homeSSID.c_str(), homePass.c_str());
    lastWifiTry = now;
  }
  if (!samplePending && uint32_t(now-lastMeasure) >= measureIntervalMs()) {
    lastMeasure = now;
    beginInaSample(now);
    samplePending = true;
  }
  if (samplePending && inaSampleReady(millis())) {
    samplePending = false;
    measure();
    renderScreen();
  }
  if (now-lastClock >= 1000UL) {
    lastClock = now;
    if (!touchCalibrating) {
      updateHeader();
      if (currentPage == 0) {
        updateWeatherTimestamp();
        updateWeatherDescription();
      }
    }
  }
  if (connected && !weatherBusy &&
      (lastWeatherTry == 0 || now-lastWeatherTry >= weatherIntervalMs())) {
    if (!requestWeather(city, false)) lastWeatherTry = now;
  }
  delay(ecoMode ? 5 : 1);
}
