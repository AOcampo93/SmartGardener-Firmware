// ===========================================================================
// portal.cpp — See portal.h.
//
// Open AP (no password) on purpose: it is a short-lived, first-contact flow,
// and only whoever is standing in front of the plant with a phone matters -- the
// same trade-off that Google Home/Chromecast/Sonos use for their own first
// pairing. Nothing critical leaks by being open: the worst case is that someone
// nearby types a foreign WiFi or pairing_code while the portal is still active,
// and the pairing_code is already single-use and expires in 60 min by the
// backend's design.
//
// WebServer (synchronous) + DNSServer instead of ESPAsyncWebServer: zero new
// lib_deps -- both already ship with the espressif32 framework -- and the portal
// does not have to serve anything else at the same time as a form.
// ===========================================================================
#include "net/portal.h"

#include <Arduino.h>
#include <DNSServer.h>
#include <WebServer.h>
#include <WiFi.h>
#include <string.h>

#include "net/nvs_store.h"
// The LED, here and not in main.cpp: run() NEVER returns to the caller
// (portal.h) -- it is a for(;;) of its own with its own service loop
// (dns.processNextRequest()/server.handleClient()) -- so the node's main loop
// (main.cpp::loop()) does not run EVEN ONCE while the portal is open. The
// blinking green of "portal open" can only be refreshed in here, in the only
// loop that actually runs often while this lasts. main.cpp already called
// ui::begin() before resolveCredentials() (which is what calls run()), so the
// module is ready: here we only need to set the state and refresh.
#include "ui/led_state.h"

namespace network {
namespace portal {
namespace {

WebServer server(80);
DNSServer dns;

// true as soon as /guardar receives a valid submission. It is processed OUTSIDE
// the handler itself (in the run() loop) so the WebServer has a chance to send
// the HTTP response before ESP.restart() -- if it restarted inside the handler,
// the phone would be left with a half-finished request, not knowing whether
// anything was saved.
volatile bool savePending = false;
uint32_t tSaved = 0;

// Replaces & < > " ' with their entities. The SSID of someone else's network is
// text we do not control and that is reflected as-is inside the served HTML:
// without this, a network with a malicious name could inject markup into the
// portal page itself.
String escapeHtml(const String& s) {
  String r;
  r.reserve(s.length());
  for (size_t i = 0; i < s.length(); i++) {
    switch (s[i]) {
      case '&':  r += "&amp;";  break;
      case '<':  r += "&lt;";   break;
      case '>':  r += "&gt;";   break;
      case '"':  r += "&quot;"; break;
      case '\'': r += "&#39;";  break;
      default:   r += s[i];
    }
  }
  return r;
}

// A single scan, done once when the portal comes up (not on every GET /): it
// takes a few seconds and is not worth repeating on every phone refresh -- if
// the network being looked for does not show up, the form always accepts the
// exact name typed by hand.
String networkList() {
  String options;
  const int n = WiFi.scanNetworks();
  String seen = ";";
  for (int i = 0; i < n && i < 30; i++) {
    const String ssid = WiFi.SSID(i);
    if (ssid.length() == 0) continue;
    const String brand = ";" + ssid + ";";
    if (seen.indexOf(brand) >= 0) continue;   // repeated network (mesh, 2.4/5 GHz)
    seen += ssid + ";";
    const String safe = escapeHtml(ssid);
    options += "<option value=\"" + safe + "\">" + safe + " (" +
                String(WiFi.RSSI(i)) + " dBm)</option>";
  }
  WiFi.scanDelete();
  return options;
}

// Translates the `code` stored in NVS (net/nvs_store.h, *_REASON) into the text
// a human actually sees -- portal.cpp is the ONLY place that decides that
// sentence, just as the backend itself always branches on `code` and never on
// text. Empty string if there is no reason (it never failed, or the last
// pairing succeeded -- see the clearing in main.cpp) or if the code is not
// recognized (defensive: NVS holding a value from a different firmware version
// must not break the portal). The four texts are fixed, written here -- there is
// never any need for escapeHtml() on what this function returns.
String warningForReason(const String& reason) {
  if (reason == store::CODE_REJECTED_REASON)
    return F("The pairing code was not accepted (invalid, expired or already "
              "used). Get a new one in the app and type it in again here.");
  if (reason == store::NETWORK_NOT_FOUND_REASON)
    return F("The chosen WiFi network was not found. Check that the name is "
              "spelled exactly the same (or pick it from the list) and try again.");
  if (reason == store::WRONG_PASSWORD_REASON)
    // The probable cause is named first, because it is right almost every time
    // and it is what the person can fix. But it is NOT stated as a certainty:
    // the reason the router reports (WIFI_REASON_AUTH_FAIL) is classified by a
    // closed Espressif binary, and there are documented cases where it shows up
    // because of a weak signal. Telling someone "your password is wrong" when it
    // was right leaves them hunting for a problem that does not exist, so the
    // second sentence gives them the other way out without overwhelming them
    // with technicalities.
    return F("The router rejected the WiFi password. Type it again "
              "carefully. If you are sure it is correct, try moving the "
              "node closer to the router: from very far away the connection is "
              "also rejected.");
  if (reason == store::SERVER_UNREACHABLE_REASON)
    return F("The node connected to the WiFi but could not talk to the server. "
              "Check that this network has real Internet access and try again.");
  return String();
}

String formPage(const String& optionsNetworks, const String& portalReason) {
  String h;
  h.reserve(3200);
  h += F("<!doctype html><html><head><meta charset=utf-8>"
         "<meta name=viewport content=\"width=device-width,initial-scale=1\">"
         "<title>SmartGardener</title><style>"
         "body{font-family:sans-serif;max-width:420px;margin:24px auto;padding:0 16px;color:#222}"
         "h1{font-size:1.25rem;margin-bottom:4px}"
         "p.sub{color:#666;margin-top:0}"
         "label{display:block;margin-top:16px;font-weight:bold}"
         "select,input{width:100%;padding:10px;margin-top:4px;box-sizing:border-box;"
         "font-size:1rem;border:1px solid #bbb;border-radius:6px}"
         "button{margin-top:22px;width:100%;padding:13px;font-size:1.05rem;"
         "background:#2e7d32;color:#fff;border:none;border-radius:6px}"
         "p.help{color:#777;font-size:.82rem;margin:4px 0 0}"
         "p.warning{background:#fff3cd;color:#7a5b00;border:1px solid #ffe69c;"
         "border-radius:6px;padding:10px 12px;margin:16px 0 0;font-size:.9rem}"
         "</style></head><body>");
  h += F("<h1>Set up your SmartGardener</h1>"
         "<p class=sub>Connect the node to your WiFi and to your plant.</p>");
  const String warning = warningForReason(portalReason);
  if (warning.length() > 0) {
    h += F("<p class=warning>&#9888; ");
    h += warning;
    h += F("</p>");
  }
  h += F("<form method=POST action=/guardar>");
  h += F("<label for=ssid>WiFi network</label><select id=ssid name=ssid>");
  h += F("<option value=\"\">-- choose your network --</option>");
  h += optionsNetworks;
  h += F("</select>");
  h += F("<p class=help>Is your network NOT in the list above? Type its "
         "exact name here -- but if you already chose it above, leave this empty: "
         "what is chosen in the list takes precedence.</p>");
  h += F("<input type=text name=ssid_manual placeholder=\"Only if your network is not listed above\">");
  h += F("<label for=pass>WiFi password</label>"
         "<input id=pass type=password name=pass autocomplete=\"off\">");
  h += F("<label for=pc>Pairing code</label>"
         "<input id=pc type=text name=pairing_code placeholder=\"GRD-XXXX\" "
         "autocapitalize=characters autocomplete=\"off\">");
  h += F("<p class=help>The app gave it to you when you created the plant. It expires in 60 minutes.</p>");
  h += F("<button type=submit>Save and connect</button>");
  h += F("</form>");
  // The hyphen is mandatory -- the backend rejects the code if it is missing --
  // and nobody should have to know that or type it by hand: this script
  // reformats the field ON EVERY keystroke -- uppercase and a hyphen after the
  // 3rd character -- so pasting the code with a hyphen, without one or in
  // lowercase always gives the same result on screen. No libraries (this page is
  // served by the node itself, with no Internet). The cursor needs separate care:
  // if it were simply "moved to the end" after every key, editing a character in
  // the middle of the code would become impossible (the cursor would jump to the
  // end on every keystroke) -- so the script counts how many "real" characters
  // (without the hyphen) there were BEFORE the cursor in the old value and
  // repositions it at that same distance in the new value, adding 1 if the
  // freshly inserted hyphen ended up before it.
  h += F("<script>"
         "(function(){"
         "var pc=document.getElementById('pc');"
         "pc.addEventListener('input',function(){"
         "var raw=pc.value;"
         "var pos=pc.selectionStart;"
         "var before=raw.slice(0,pos).replace(/-/g,'').length;"
         "var clean=raw.toUpperCase().replace(/-/g,'');"
         "var f=clean.length>3?clean.slice(0,3)+'-'+clean.slice(3):clean;"
         "pc.value=f;"
         "var np=before+(before>3?1:0);"
         "pc.setSelectionRange(np,np);"
         "});"
         "})();"
         "</script>");
  h += F("</body></html>");
  return h;
}

void handleRoot(const String& optionsNetworks, const String& portalReason) {
  server.send(200, "text/html", formPage(optionsNetworks, portalReason));
}

// Any route that is not ours: 302 to "/". It is what makes a modern phone detect
// a "captive portal" and open the page just by connecting to the AP, without the
// user having to type a URL.
void handleNotFound() {
  server.sendHeader("Location", String("http://") + WiFi.softAPIP().toString() + "/", true);
  server.send(302, "text/plain", "");
}

void handleSave() {
  // The dropdown ALWAYS wins when something is chosen: if the user selected a
  // network from the list, that is their choice, and the manual field (meant
  // only for when the network being looked for does not show up in the scan, see
  // formPage()) must not silently override it. It used to be the other way
  // around -- the manual field won if it had ANY content -- and a manual field
  // with leftover junk (browser autofill, a default value, whatever) silently
  // swallowed the network the user had in fact chosen from the dropdown: the
  // node ended up retrying forever a network that does not exist, with no
  // warning.
  String ssid = server.arg("ssid");
  if (ssid.length() == 0) ssid = server.arg("ssid_manual");
  String pass = server.arg("pass");
  String code = server.arg("pairing_code");
  ssid.trim();
  code.trim();

  if (ssid.length() == 0) {
    server.send(400, "text/html",
                   "<!doctype html><meta charset=utf-8>"
                   "<body style='font-family:sans-serif'>"
                   "<p>You need to choose or type a WiFi network. "
                   "<a href=/>Back</a></p></body>");
    return;
  }

  store::saveWifi(ssid.c_str(), pass.c_str());
  store::savePairingCode(code.c_str());

  server.send(200, "text/html",
                "<!doctype html><meta charset=utf-8>"
                "<body style='font-family:sans-serif;max-width:420px;"
                "margin:40px auto;padding:0 16px'>"
                "<h1>Saved</h1>"
                "<p>The node is restarting and will connect to your network. "
                "You can close this page.</p></body>");

  // It is flagged HERE, not restarted here: run() gives the response above time
  // to really reach the phone before tearing down the AP.
  savePending = true;
  tSaved = millis();
}

}  // namespace

void run(const char* device_id) {
  WiFi.mode(WIFI_AP_STA);   // AP_STA, not just AP: STA is needed in order to scan

  // Short, readable suffix: the last 6 characters of the device_id are enough to
  // tell nodes apart without ending up with a huge SSID (WiFi limits the SSID to
  // 32 bytes).
  const size_t len = strlen(device_id);
  const char* suffix = len > 6 ? device_id + (len - 6) : device_id;
  char apName[40];
  snprintf(apName, sizeof(apName), "Jardinero-%s", suffix);

  WiFi.softAP(apName);
  delay(200);   // softAP takes a moment to really have the IP ready
  const IPAddress ip = WiFi.softAPIP();

  Serial.println();
  Serial.println("== CONFIGURATION PORTAL =======================================");
  Serial.println("No valid credentials. From your phone, connect to the");
  Serial.printf("WiFi network \"%s\" (no password) and open a browser --\n", apName);
  Serial.printf("it should appear on its own; if not, go to http://%s/\n", ip.toString().c_str());

  const String optionsNetworks = networkList();

  // Reason for the last failure (if any), read from NVS -- it survives the
  // reboot that separates the moment of the failure from the moment the portal is
  // shown again (see the big comment on portal_reason in net/nvs_store.h). NVS is
  // already open by this point at the three places that lead here
  // (resolveCredentials()/handshake()/loop() in main.cpp: all three run after
  // store::begin()).
  const String portalReason = store::load().portal_reason;

  dns.start(53, "*", ip);
  server.on("/", HTTP_GET, [&optionsNetworks, &portalReason]() {
    handleRoot(optionsNetworks, portalReason);
  });
  server.on("/guardar", HTTP_POST, handleSave);
  server.onNotFound(handleNotFound);
  server.begin();

  // Deliberate diagnostic (same style as main.cpp/measure() with photo
  // readings): the portal runs BEFORE any TLS context exists (the backend's
  // HTTPS, MQTT) -- see portal.h and setup() in main.cpp -- so this figure is, by
  // design, comparable with "boot, no TLS or portal open yet" (setup(), earlier
  // in the log) except for what the AP + the scan + WebServer + DNSServer cost,
  // already up at this point. It is left here so it can really be seen on the
  // board, not just deduced from the code flow.
  Serial.printf("free heap  : %u bytes (portal active: AP+WebServer+DNSServer up)\n",
                (unsigned)ESP.getFreeHeap());
  Serial.println("===============================================================");

  savePending = false;
  ui::setState(ui::LedState::NO_WIFI);   // slow blinking green: portal open
  for (;;) {
    dns.processNextRequest();
    server.handleClient();
    ui::update();   // see the comment on the #include above: this is the only place where it can run

    if (savePending && millis() - tSaved > 1500) {
      Serial.println("[PORTAL] configuration saved. Restarting...");
      delay(150);
      ESP.restart();
    }
    delay(2);
  }
}

}  // namespace portal
}  // namespace network
