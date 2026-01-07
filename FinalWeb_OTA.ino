#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include <ESPmDNS.h>

/* ---------------------------------------------------------------------
 *  CONSTANTS & MACROS
 * ------------------------------------------------------------------ */
#define MAX_BIN_SIZE           (60U * 1024U)
#define FLASH_STM32_BASE_ADDR   0x08000000UL
#define BLOCK_SIZE              0xFFU

/* Boot‑loader protocol bytes */
#define CMD_SYNC                  0x7FU
#define CMD_WR_MEMORY             0x31U
#define CMD_WR_MEMORY_INV         0xCEU
#define CMD_ERASE_EXT             0x44U
#define CMD_ERASE_EXT_INV         0xBBU
#define CMD_GLOBAL_MASS_ERASE     0xFFU
#define CMD_GLOBAL_MASS_ERASE_INV 0x00U

/* Acknowledgements */
#define ACK                    0x79U
#define NACK                   0x1FU

/* GPIOESP32 – STM32 control lines  */
#define CTR_RESET_PIN          18U
#define CTR_BOOT0_PIN          19U
#define UART_TX_PIN            17U
#define UART_RX_PIN            16U

#define LED_BUILT_IN           2U

/* Timing (ms) */
#define RESET_PULSE_MS         50U
#define BOOT_DELAY_MS          100U
#define ACK_TIMEOUT_MS         1000U
#define ERASE_TIMEOUT_MS       10000U
#define WRITE_ACK_TIMEOUT_MS   5000U

/* ---------------------------------------------------------------------
 *  TYPES
 * ------------------------------------------------------------------ */
typedef enum
{
  ST_WAIT = 0,
  ST_INIT,
  ST_ERASE,
  ST_WRITE,
  ST_RESET_STM32
} Boot_state_t;

typedef enum
{
  POST_UPLOAD = 0,
  POST_ERASE
} PostAction_t;

typedef enum
{
  STAT_NACK = 0,
  STAT_OK,
  STAT_TIMEOUT,
  STAT_PARAM,
  STAT_UNKNOWN
} Status_t;

/* ---------------------------------------------------------------------
 *  GLOBAL DATA
 * ------------------------------------------------------------------ */
HardwareSerial g_uart(1);
AsyncWebServer g_server(80);
AsyncWebSocket g_ws("/ws");

Boot_state_t  g_state          = ST_WAIT;
PostAction_t  g_postAction     = POST_UPLOAD;
bool          g_processStarted = false;
char          g_statusTxt[48]  = "Check connection";
int           g_progressPct    = 0;

uint8_t       g_binBuf[MAX_BIN_SIZE];
size_t        g_binLen         = 0U;

/* ---------------------------------------------------------------------
 *  FORWARD DECLARATIONS (prototype form, named parameters) 
 * ------------------------------------------------------------------ */
static void  setupBoard(void);
static void  setupWifi(void);
static void  setupServer(void);
static void  setProgress(const char * msg, int pct);
static void  wsBroadcast(void);

static void  taskInit(void);
static void  taskErase(void);
static void  taskWrite(void);
static void  taskReset(void);
static Status_t waitForAck(uint32_t timeoutMs);
static Status_t writeMemory(uint32_t address, const uint8_t * data, size_t len);

/* ---------------------------------------------------------------------
 *  APPLICATION ENTRY POINTS
 * ------------------------------------------------------------------ */
void setup(void)
{
  setupBoard();
  setupWifi();
  setupServer();
}

void loop(void)
{
  if (g_processStarted)
  {
    switch (g_state)
    {
      case ST_WAIT:
      {
        g_processStarted = false;
        break;
      }

      case ST_INIT:
      {
        taskInit();
        break;
      }

      case ST_ERASE:
      {
        taskErase();
        break;
      }

      case ST_WRITE:
      {
        taskWrite();
        break;
      }

      case ST_RESET_STM32:
      {
        taskReset();
        break;
      }

      default:
      {
        g_processStarted = false;
        break;
      }
    }
  }
}

/* ---------------------------------------------------------------------
 *  STATE MACHINE TASKS
 * ------------------------------------------------------------------ */
static void taskInit(void)
{
  Serial.println("[INIT] Entering STM32 bootloader UART mode...");
  setProgress("Enter STM32 bootloader UART mode",0);

  digitalWrite(CTR_BOOT0_PIN, HIGH);
  delay(10U);
  digitalWrite(CTR_RESET_PIN, LOW);
  delay(RESET_PULSE_MS);
  digitalWrite(CTR_RESET_PIN, HIGH);
  delay(BOOT_DELAY_MS);

/*Clear buffer uart because baudrate test*/
  while (g_uart.available() > 0)
  {
    (void)g_uart.read();
  }

/*Send command enter system boot uart mode*/
  g_uart.write(CMD_SYNC);

  if (waitForAck(ACK_TIMEOUT_MS) == STAT_OK)
  {
    Serial.println("[INIT] Connect Bootloader UART mode");
    setProgress("Connect->bootloader", 0);
    g_state = ST_ERASE;
  }
  else
  {
    Serial.println("[INIT] Failed Returning to WAIT.");
    setProgress("Connect failed", 0);
    g_state = ST_WAIT;
  }
}

static void  taskErase(void) {
  Serial.println("[ERASE] Sending Extended Erase command...");
  setProgress("Connect->Erase Progress",0);

  g_uart.write(CMD_ERASE_EXT);
  g_uart.write(CMD_ERASE_EXT_INV);


  if(waitForAck(ACK_TIMEOUT_MS) == STAT_OK){

    /**/
    g_uart.write(CMD_GLOBAL_MASS_ERASE); // MSB
    g_uart.write(CMD_GLOBAL_MASS_ERASE); // LSB
    g_uart.write(CMD_GLOBAL_MASS_ERASE_INV); // XOR

    uint32_t t0 = millis();
    while(waitForAck(100) != STAT_OK){
      int pct = min((int)((millis() - t0) / 100), 99); /*divide 100 because what timeout is 10000*/
      setProgress("ERASING", pct);
      if (millis() - t0 > ERASE_TIMEOUT_MS) {
        setProgress("ERASE_TIMEOUT",pct); 
        Serial.println("[ERASE] Erase Timeout");
        g_state = ST_WAIT;
        break;
      }
      delay(1);
      yield();
    }
    if (g_state != ST_WAIT){
      setProgress("ERASING", 100);
      Serial.println("[ERASE] Done Erase");
      if(g_postAction == POST_UPLOAD){
        g_state = ST_WRITE;
      }else if(g_postAction == POST_ERASE){
        g_state = ST_RESET_STM32;
      }
    }
  }else{
    Serial.println("[ERASE] Erase NACK");
    g_state = ST_WAIT;
  }
}


static void taskWrite(void)
{
  Serial.println("[WRITE] Sending .bin to STM32...");
  setProgress("Writing", 0);

  uint32_t base_addr = FLASH_STM32_BASE_ADDR;
  size_t offset = 0U;
  Status_t result = STAT_OK;
  const uint8_t block_size = 0xFF; /*add 256 byte 0 -255*/

  for (size_t offset = 0; offset < g_binLen; offset += block_size) {
      size_t chunkLen = min((size_t)block_size, g_binLen - offset);
      uint32_t addr = base_addr + offset;
      int pct = (offset * 100) / g_binLen; /*change to percent*/
      setProgress("WRITING Progress",pct);
      
      /*Write memory*/
      if ((writeMemory(addr, &g_binBuf[offset], chunkLen) != STAT_OK)) {
        Serial.printf("[WRITE] Failed at offset 0x%X\n", offset);
        g_state = ST_WAIT;
        setProgress("WRITING Fail",pct);
        break;
      }  
  }
  if(g_state != ST_WAIT){
    setProgress("WRITING DONE",100);
    Serial.println("[WRITE] Upload completed. Resetting STM32...");
    g_state = ST_RESET_STM32;
  }else{
    /*Do not thing*/
  }
}


static Status_t writeMemory(uint32_t address, const uint8_t * data, size_t len)
{
  Status_t result = STAT_OK;
  uint8_t buf[1U + BLOCK_SIZE + 1U]; /*number,data,checksum*/
  uint8_t checksum = 0U;

  g_uart.write(CMD_WR_MEMORY);
  g_uart.write(CMD_WR_MEMORY_INV);
  result = waitForAck(ACK_TIMEOUT_MS);

  if (result == STAT_OK)
  {
    uint8_t addrBuf[5U];
    addrBuf[0] = (uint8_t)((address >> 24) & 0xFFU);
    addrBuf[1] = (uint8_t)((address >> 16) & 0xFFU);
    addrBuf[2] = (uint8_t)((address >> 8) & 0xFFU);
    addrBuf[3] = (uint8_t)(address & 0xFFU);
    addrBuf[4] = addrBuf[0] ^ addrBuf[1] ^ addrBuf[2] ^ addrBuf[3];

    g_uart.write(addrBuf, 5U);
    result = waitForAck(ACK_TIMEOUT_MS);
  }

  if (result == STAT_OK)
  {
    buf[0] = (uint8_t)(len - 1U); /*protocol number - 1*/
    memcpy(&buf[1], data, len);
    checksum = buf[0];

    for (size_t i = 0U; i < len; ++i)
    {
      checksum ^= data[i];
    }

    buf[1U + len] = checksum; 
    g_uart.write(buf, len + 2U); /*dnumber + data + cksum , round to send*/
    Serial.printf("[WRITE] at address: 0x%X\n", address);
    result = waitForAck(WRITE_ACK_TIMEOUT_MS);
  }

  return result;
}

static void taskReset(void)
{
  Serial.println("[RESET] Resetting STM32");
  digitalWrite(CTR_BOOT0_PIN, LOW);
  digitalWrite(CTR_RESET_PIN, LOW);
  delay(RESET_PULSE_MS);
  digitalWrite(CTR_RESET_PIN, HIGH);
  delay(BOOT_DELAY_MS);
  g_state = ST_WAIT;
  setProgress("DONE", 100);
}

static Status_t waitForAck(uint32_t timeoutMs)
{
  Status_t result = STAT_TIMEOUT;
  uint32_t start = millis();
  bool done = false;

  while ((millis() - start) < timeoutMs)
  {
    if (g_uart.available() > 0)
    {
      uint8_t response = (uint8_t)g_uart.read();

      if (response == ACK)
      {
        result = STAT_OK;
      }
      else if (response == NACK)
      {
        result = STAT_NACK;
      }
      else
      {
        result = STAT_UNKNOWN;
      }
      done = true;
    }

    if (done)
    {
      break;
    }
  }

  return result;
}


/* ---------------------------------------------------------------------
 *  SETUP TASKS
 * ------------------------------------------------------------------ */
static void setProgress(const char * msg, int pct)
{
  strncpy(g_statusTxt, msg, sizeof(g_statusTxt) - 1U);
  g_statusTxt[sizeof(g_statusTxt) - 1U] = '\0';
  g_progressPct = pct;
  wsBroadcast();
}

static void wsBroadcast(void)
{
  char payload[128];
  (void)snprintf(payload, sizeof(payload), "{\"state\":\"%s\",\"progress\":%d}", g_statusTxt, g_progressPct);
  g_ws.textAll(payload);
}

static void setupBoard(void)
{
  pinMode(LED_BUILT_IN,OUTPUT);
  pinMode(CTR_BOOT0_PIN, OUTPUT);
  pinMode(CTR_RESET_PIN, OUTPUT);
  digitalWrite(CTR_BOOT0_PIN, LOW);
  digitalWrite(CTR_RESET_PIN, HIGH);
  digitalWrite(LED_BUILT_IN,LOW);

  g_uart.begin(9600, SERIAL_8E1, UART_RX_PIN, UART_TX_PIN);
  Serial.begin(115200);
  delay(100);

}

static void setupWifi(void)
{
  WiFi.begin("Belt","xxxxxxxx");
  delay(100U);

  Serial.println("[WiFi] Connecting to WiFi...");
  
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }

  if (!MDNS.begin("Beruto")) {   // Set the hostname to "Beruto.local"
    Serial.println("Error setting up MDNS responder!");
    while(1) {
      delay(1000);
    }
  }

  digitalWrite(LED_BUILT_IN,HIGH);
  Serial.println("mDNS responder started");
}

void setupServer(){

  g_server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    request->send(200, "text/html",uploadFormHTML());
  });

  g_server.on("/upload", HTTP_POST,
    [](AsyncWebServerRequest *request) { /*on request when web upload done*/
      request->send(200, "text/plain", "Upload Complete!"); /*check this line*/
      Serial.printf("[UPLOAD] DONE: %u bytes\n", g_binLen);
    },/*call when receive chunk*/
    [](AsyncWebServerRequest *request, String filename, size_t index, uint8_t *data, size_t len, bool final) {
      if (index == 0) {
        g_binLen = 0;
        Serial.println("[UPLOAD] START");
      }

      if (g_binLen + len <= MAX_BIN_SIZE) {
        Serial.printf("binLen : %d len: %d \r\n",g_binLen,len);
        memcpy(&g_binBuf[g_binLen], data, len);
        g_binLen += len;
      } else {
        Serial.println("❌ Buffer Overflow");
      }

      if (final) {
        Serial.printf("[UPLOAD] File: %s, Size: %u bytes\n", filename.c_str(), g_binLen);
        Serial.println("[UPLOAD] Triggering bootloader...");

        g_processStarted = true;
        g_state = ST_INIT;
        g_postAction = POST_UPLOAD;
      }
    }
  );
  g_server.on("/erase", HTTP_POST,
    [](AsyncWebServerRequest *request) {
      g_binLen = 0;
      memset(g_binBuf, 0xFF, MAX_BIN_SIZE);
      g_processStarted = true;
      g_state = ST_INIT;
      g_postAction = POST_ERASE;
      request->send(200, "text/plain", "Flash buffer erased!");
      Serial.println("[ERASE] binBuf cleared");
    }
  );

  g_ws.onEvent([](AsyncWebSocket*,AsyncWebSocketClient*,AwsEventType,void*,uint8_t*,size_t){});
  g_server.addHandler(&g_ws);
  g_server.begin();
  Serial.println("[Server] Started");
  setProgress("Pending",0);
}



/* ---------------------------------------------------------------------
 *  HTML + CSS + JAVASCRIPT
 * ------------------------------------------------------------------ */
 
const char* uploadFormHTML() {
  return R"rawliteral(
<!DOCTYPE html>
<html>
<head>
  <meta charset="UTF-8">
  <title>ESP32_BIN to STM32</title>
  <style>
    body {
      font-family: sans-serif;
      text-align: center;
      margin-top: 20px;
    }

    .bar {
      display: inline-block;
      width: 260px;
      padding: 6px;
      background: #d9d9d9;
      border-radius: 4px;
      margin: 4px 0;
    }

    .btn {
      padding: 8px 28px;
      border: 0;
      border-radius: 4px;
      font-weight: bold;
      cursor: pointer;
    }

    .upload {
      background: #4adbd9;
      color: #fff;
    }

    .erase {
      background: #f23c0f;
      color: #fff;
    }

    #progress {
      width: 100%;
      background: #ddd;
      border-radius: 6px;
      margin-top: 10px;
    }

    #bar {
      width: 0%;
      background: #4adbd9;
      color: #fff;
      border-radius: 6px;
      padding: 4px 0;
      font-size: 12px;
    }

    #light {
      width: 14px;
      height: 14px;
      border-radius: 50%;
      display: inline-block;
      background: #ccc;
      margin-left: 6px;
    }

    .green {
      background: #00c853 !important;
    }

    .red {
      background: #d50000 !important;
    }

    .orange {
       background: #f23c0f !important; /* same color as erase button */
    }
  </style>
</head>
<body>
  <h2>Upload .bin ESP32</h2>

  <!-- File Path Display -->
  <div id="path" class="bar">Path</div>
  <input id="file" type="file" name="firmware" onchange="showName(this)">
  <!-- user choose file  and when change file call showName -->
  <br><br>

  <!-- Buttons -->
  <button id="btnUp" class="btn upload" onclick="sendUpload()">Upload</button>
  <button id="btnErase" class="btn erase" onclick="sendErase()">ERASE</button>

  <!-- Status -->
  <div id="status" class="bar">State: NONE <span id="light"></span></div>
  <!-- Show light Green or red --> 

  <!-- Progress Bar   change width and % progress-->
  <div id="progress">
    <div id="bar">0%</div>
  </div>

  <script>
    let currentProcess = '';  // check status user "upload" or "erase"
    function showName(input) { // choose input.files[0].name inside <div id = "path">
      const bar = document.getElementById('path');
      bar.textContent = input.files.length ? input.files[0].name : 'Path';
    }

    function lockUI(lock) {
      document.getElementById('btnUp').disabled    = lock;
      document.getElementById('btnErase').disabled = lock;
    }
    /*check user choose file .bin and lock UI and update state : and create FormDate to POST/upload in esp32*/
    async function sendUpload() {
      currentProcess = 'upload';
      const fileInput = document.getElementById('file');
      const file = fileInput.files[0];

      // If no file is selected, show alert
      if (!file) {
        alert('Please choose a file');
        return;
      }

      // ✅ Check if file extension is .bin (case-insensitive)
      if (!file.name.toLowerCase().endsWith('.bin')) {
        alert('❌ Only .bin files are allowed');
        fileInput.value = ''; // Clear the file input
        document.getElementById('path').textContent = 'Path'; // Reset displayed filename
        return;
      }

      // Disable the buttons during upload
      lockUI(true);
      document.getElementById('status').innerHTML =
        'State: UPLOADING… <span id="light" class=""></span>';

      // Prepare form data for upload
      const fd = new FormData();
      fd.append('firmware', file);

      try {
        await fetch('/upload', { method: 'POST', body: fd }); // Send file to server
      } catch (e) {
        alert('Upload error'); // If error, show message
        lockUI(false); // Re-enable buttons
      }
    }   


    async function sendErase() {
      currentProcess = 'erase';
      lockUI(true);
      document.getElementById('status').innerHTML = 
        'State: ERASING… <span id="light" class=""></span>';

      try {
        await fetch('/erase', { method: 'POST' });
      } catch (e) {
        alert('Erase error');
        lockUI(false);
      }
    }

    const ws = new WebSocket('ws://' + location.host + '/ws');

    ws.onmessage = function(e) {
      let j = JSON.parse(e.data);
      document.getElementById('status').innerHTML = 
        'State: ' + j.state + ' <span id="light" class=""></span>';

      let b = document.getElementById('bar');
      b.style.width  = j.progress + '%';
      b.textContent  = j.progress + '%';

      if (j.state.includes('ERASING')) {
      b.className = 'orange';
    } else if (j.state.includes('WRITING')) {
      b.className = 'upload';
     } else if (['Ready to use STM32', 'WRITING DONE', 'DONE'].includes(j.state)) {
  b.className = (currentProcess === 'erase') ? 'orange' : 'upload';
}else {
      b.className = '';
    }

      let light = document.getElementById('light');
      if (j.state.includes('Fail') || j.state.includes('TIMEOUT')) {
        light.className = 'red';
      } else if (j.progress >= 100 && j.state !== 'NONE') {
        light.className = 'green';
      } else {
        light.className = '';
      }

      if (j.state === 'DONE' || j.state.includes('Fail') || j.state.includes('TIMEOUT')) {
        lockUI(false);
      }
    };

    ws.onclose = () => {
      document.getElementById('status').textContent = 'WS CLOSED';
    };
  </script>
</body>
</html>
)rawliteral";
}
