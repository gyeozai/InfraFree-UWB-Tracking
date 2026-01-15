/*
 * ===================================================================
 *                       ESP32 ANCHOR MASTER (A)
 *           SS-TWR Initiator + TDMA Control + WebSocket Gateway
 * ===================================================================
 * 
 * * Role: Communication Hub & Data Aggregator
 * 1. UWB TDMA Scheduler: Controls sequence A -> B -> C to avoid collisions.
 * 2. Data Aggregation: Collects ranges (d_A, d_B, d_C).
 * 3. Edge Filtering: Implements Median Filter with Hampel Identifier.
 * 4. WiFi Connectivity (WebSocket Client):
 * - Upload: Sends [d_A, d_B, d_C] to Laptop/Server.
 * - Download: Receives Control Cmds (Manual) or [distance, heading_error] (Auto).
 * 5. Actuation Interface: Forwards commands to Arduino UNO.
 * 
 * ===================================================================
 *                        HARDWARE CONNECTIONS
 * ===================================================================
 * 
 * * [DW3000 SPI Connection]
 * +-----------------+----------------+
 * | ESP32-A         | DW3000         |
 * +-----------------+----------------+
 * | GPIO 4 (SS)     | CS             |
 * | GPIO 18 (SCK)   | SCK            |
 * | GPIO 23 (MOSI)  | MOSI           |
 * | GPIO 19 (MISO)  | MISO           |
 * | GPIO 27 (RST)   | RST            |
 * | GPIO 34 (IRQ)   | IRQ            |
 * +-----------------+----------------+
 * 
 * * [Slave Connections]
 * +------------------+-------------------+-------------------+
 * | Master (ESP32-A) | Slave 1 (ESP32-B) | Slave 2 (ESP32-C) |
 * +------------------+-------------------+-------------------+
 * | GPIO 12 (TX)     | GPIO 17 (RX)      |                   |
 * | GPIO 13 (RX)     | GPIO 16 (TX)      |                   |
 * | GPIO 21 (TX)     |                   | GPIO 13 (RX)      |
 * | GPIO 22 (RX)     |                   | GPIO 12 (TX)      |
 * +------------------+-------------------+-------------------+
 * 
 * * [Arduino Connection]
 * +-----------------+----------------+
 * | ESP32-A Master  | Arduino UNO    |
 * +-----------------+----------------+
 * | GPIO 17 (TX2)   | Pin 12 (RX)    |
 * | GPIO 16 (RX2)   | Pin 13 (TX)    |
 * +-----------------+----------------+
 * 
 * ===================================================================
 */

#include <WiFi.h>
#include <WebSocketsClient.h>
#include "dw3000.h"
#include <SoftwareSerial.h>

#define APP_NAME "SS TWR ANCHOR MASTER (A)"

// =================================================================================
//                         SIMPLE 1D KALMAN FILTER
// =================================================================================
class SimpleKalmanFilter {
    private:
      float _err_measure;
      float _err_estimate;
      float _q;
      float _current_estimate;
      float _last_estimate;
      float _kalman_gain;
    
    public:
      /**
       * @param mea_e Measurement Uncertainty (R) - How much do we trust the sensor?
       * (Higher = less trust/more noise)
       * @param est_e Estimation Uncertainty (P)  - Initial error estimate.
       * @param q     Process Noise (Q)           - How fast does the value change?
       * (Lower = smoother/higher inertia; Higher = faster response)
       */
      SimpleKalmanFilter(float mea_e, float est_e, float q) {
        _err_measure = mea_e;
        _err_estimate = est_e;
        _q = q;
        _current_estimate = 0;
        _last_estimate = 0;
      }
    
      float updateEstimate(float mea) {
        // 1. Calculate Kalman Gain
        _kalman_gain = _err_estimate / (_err_estimate + _err_measure);
        
        // 2. Update estimate
        _current_estimate = _last_estimate + _kalman_gain * (mea - _last_estimate);
        
        // 3. Update error estimate
        _err_estimate =  (1.0 - _kalman_gain) * _err_estimate + fabs(_last_estimate - _current_estimate) * _q;
        
        // 4. Update last estimate
        _last_estimate = _current_estimate;
    
        return _current_estimate;
      }
    
      // Initialize the filter to avoid starting from zero
      void setEstimate(float est) {
        _current_estimate = est;
        _last_estimate = est;
        _err_estimate = _err_measure; // Reset error estimate
      }
    };

// Kalman Parameters:
// R (Measurement Noise): UWB Jitter is approx 10~20cm -> 0.1/0.2
// Q (Process Noise): Human/Robot movement speed -> 0.01/0.05
SimpleKalmanFilter kf_A(0.1, 0.1, 0.05);
SimpleKalmanFilter kf_B(0.1, 0.1, 0.05);
SimpleKalmanFilter kf_C(0.1, 0.1, 0.05);

// Initialization flags
bool kf_initialized_A = false;
bool kf_initialized_B = false;
bool kf_initialized_C = false;

// =================================================================================
//                         WIFI & WEBSOCKET SETTINGS
// =================================================================================
// TODO: Enter your WiFi Credentials here
const char* ssid = "WIFI_SSID";
const char* eap_identity = "YOUR_IDENTITY"; // For Enterprise WPA (if used)
const char* eap_password = "YOUR_PASSWORD"; // For Enterprise WPA (if used)

// Laptop WebSocket Server Configuration
// TODO: Update with your Laptop's IP Address
const char* ws_host = "10.5.1.184";
const int ws_port = 8765;

// =================================================================================
//                             PIN CONFIGURATION
// =================================================================================
// DW3000 Pins
const uint8_t PIN_RST = 27;
const uint8_t PIN_IRQ = 34;
const uint8_t PIN_SS  = 4;

// UART2: Communication with Arduino UNO
#define ARDUINO_RXD 16
#define ARDUINO_TXD 17

// UART1: Communication with Slave B (GPIO 12,13)
#define SLAVE_B_TX 12
#define SLAVE_B_RX 13

// UART1: Communication with Slave C (GPIO 21,22)
#define SLAVE_C_TX 21
#define SLAVE_C_RX 22

// =================================================================================
//                             SYSTEM PARAMETERS
// =================================================================================
// Operation Modes
enum OperationMode {
    MODE_MANUAL = 0,
    MODE_AUTO_FOLLOW = 1
};
OperationMode currentMode = MODE_AUTO_FOLLOW;

// Global Timing
#define RANGING_INTERVAL_MS 50 // Global Update Rate (~20Hz)

// Hampel Filter Parameters
#define FILTER_WINDOW_SIZE 5
#define HAMPEL_THRESHOLD 3.0  // Outlier threshold (Multiple of MAD)

// =================================================================================
//                             UWB CONFIGURATION
// =================================================================================
static dwt_config_t config = {
    5,               /* Channel number. */
    DWT_PLEN_128,    /* Preamble length. */
    DWT_PAC8,        /* Preamble acquisition chunk size. */
    9,               /* TX preamble code. */
    9,               /* RX preamble code. */
    1,               /* SFD type */
    DWT_BR_6M8,      /* Data rate. */
    DWT_PHRMODE_STD, /* PHY header mode. */
    DWT_PHRRATE_STD, /* PHY header rate. */
    (129 + 8 - 8),   /* SFD timeout */
    DWT_STS_MODE_OFF,
    DWT_STS_LEN_64,
    DWT_PDOA_M0
};

// Antenna Delays
// TODO: You should calibrate each board individually for accurate ranging.
#define TX_ANT_DLY 16385
#define RX_ANT_DLY 16385

// Timing Constraints
#define POLL_TX_TO_RESP_RX_DLY_UUS 240
#define RESP_RX_TIMEOUT_UUS 2000

// =================================================================================
//                             MESSAGE FRAME FORMAT
// =================================================================================
static uint8_t tx_poll_msg[] = {0x41, 0x88, 0, 0xCA, 0xDE, 'W', 'A', 'V', 'E', 0xE0, 0, 0};
static uint8_t rx_resp_msg[] = {0x41, 0x88, 0, 0xCA, 0xDE, 'V', 'E', 'W', 'A', 0xE1, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0};

#define ALL_MSG_COMMON_LEN 10
#define ALL_MSG_SN_IDX 2
#define RESP_MSG_POLL_RX_TS_IDX 10
#define RESP_MSG_RESP_TX_TS_IDX 14
#define RESP_MSG_TS_LEN 4
static uint8_t frame_seq_nb = 0;

#define RX_BUF_LEN 20
static uint8_t rx_buffer[RX_BUF_LEN];
static uint32_t status_reg = 0;

extern dwt_txconfig_t txconfig_options;

// =================================================================================
//                             GLOBAL VARIABLES
// =================================================================================
WebSocketsClient webSocket;
HardwareSerial SerialArduino(2);  // UART2 for Arduino

// Independent SoftwareSerial instances for Slaves
SoftwareSerial SerialSlaveB;
SoftwareSerial SerialSlaveC;

// Ranging Buffers (for Hampel Filter)
float distBuffer_A[FILTER_WINDOW_SIZE];
float distBuffer_B[FILTER_WINDOW_SIZE];
float distBuffer_C[FILTER_WINDOW_SIZE];
int bufferIndex = 0;
bool bufferFilled = false;

// Current Distance Values
float current_d_A = NAN;
float current_d_B = NAN;
float current_d_C = NAN;

// Time Management
unsigned long lastRangingTime = 0;

// Smoothing & Rate Limiting for Arduino Communication
float smooth_heading_error = 0;
unsigned long lastArduinoSendTime = 0;
const unsigned long ARDUINO_SEND_INTERVAL = 100; // 10Hz
const float HEADING_ALPHA = 0.3;  // Smoothing factor (smaller is smoother)

// =================================================================================
//                             FUNCTION DECLARATIONS
// =================================================================================
double performLocalRanging();
float requestSlaveB();
float requestSlaveC();
float requestSlaveDistance();
float hampelFilter(float newValue, float* buffer, int size);
void sendDistancesToLaptop();
void processWebSocketMessage(String& message);

// =================================================================================
//                             WEBSOCKET CALLBACKS
// =================================================================================
void webSocketEvent(WStype_t type, uint8_t* payload, size_t length) {
    switch (type) {
        case WStype_DISCONNECTED:
            Serial.println("[WS] Disconnected!");
            break;
            
        case WStype_CONNECTED:
            Serial.println("[WS] Connected to server");
            webSocket.sendTXT("{\"type\":\"hello\",\"device\":\"ESP32-A\"}");
            break;
            
        case WStype_TEXT: {
            String message = String((char*)payload);
            Serial.print("[WS] Received: ");
            Serial.println(message);
            processWebSocketMessage(message);
            break;
        }
        
        case WStype_ERROR:
            Serial.println("[WS] Error!");
            break;
            
        default:
            break;
    }
}

// =================================================================================
//                         PROCESS WEBSOCKET MESSAGES
// =================================================================================
void processWebSocketMessage(String& message) {
    /* * Supported Formats:
     * Manual Cmd: {"type":"cmd","cmd":"f"}  (f=forward, s=stop, etc.)
     * Auto Cmd:   {"type":"ctrl","distance":1.5,"heading_error":15.3}
     * Mode Sw:    {"type":"mode","mode":"manual"} or "auto"
     */

    if (message.indexOf("\"type\":\"mode\"") >= 0) {
        // Switch Operation Mode

        if (message.indexOf("\"mode\":\"auto\"") >= 0) {
            currentMode = MODE_AUTO_FOLLOW;
            SerialArduino.println("M:AUTO");
            Serial.println("Mode switched to AUTO_FOLLOW");
        } else if (message.indexOf("\"mode\":\"manual\"") >= 0) {
            currentMode = MODE_MANUAL;
            SerialArduino.println("M:MANUAL");
            Serial.println("Mode switched to MANUAL");
        }
    }
    else if (message.indexOf("\"type\":\"cmd\"") >= 0) {
        // Forward Manual Command to Arduino

        if (currentMode == MODE_MANUAL) {
            int cmdIdx = message.indexOf("\"cmd\":\"");
            if (cmdIdx >= 0) {
                char cmd = message.charAt(cmdIdx + 7);
                SerialArduino.println(cmd);
                Serial.print("Forwarded command: ");
                Serial.println(cmd);
            }
        }
    }
    else if (message.indexOf("\"type\":\"ctrl\"") >= 0) {
        // Process Auto-Follow Command

        if (currentMode == MODE_AUTO_FOLLOW) {
            // 1. Parse JSON
            float distance = 0, raw_heading_error = 0;
            
            int distIdx = message.indexOf("\"distance\":");
            if (distIdx >= 0) {
                int endIdx = message.indexOf(",", distIdx);
                if (endIdx < 0) endIdx = message.indexOf("}", distIdx);
                distance = message.substring(distIdx + 11, endIdx).toFloat();
            }
            
            int headIdx = message.indexOf("\"heading_error\":");
            if (headIdx >= 0) {
                int endIdx = message.indexOf(",", headIdx);
                if (endIdx < 0) endIdx = message.indexOf("}", headIdx);
                raw_heading_error = message.substring(headIdx + 16, endIdx).toFloat();
            }
            
            // 2. Smooth Heading Error (EMA Filter)
            smooth_heading_error = (HEADING_ALPHA * raw_heading_error) + 
                                   ((1.0 - HEADING_ALPHA) * smooth_heading_error);

            // 3. Rate Limit to Arduino (10Hz)
            unsigned long now = millis();
            if (now - lastArduinoSendTime >= ARDUINO_SEND_INTERVAL) {
                lastArduinoSendTime = now;
                
                // Format: "A:[Distance],[SmoothedHeading]"
                SerialArduino.print("A:");
                SerialArduino.print(distance, 2);
                SerialArduino.print(",");
                SerialArduino.println(smooth_heading_error, 2); // <--- 改傳平滑值
            }
        }
    }
}

// =================================================================================
//                                   SETUP
// =================================================================================
void setup() {
    // Debug Serial
    UART_init();
    test_run_info((unsigned char *)APP_NAME);
    
    // UART for Arduino (UART2)
    SerialArduino.begin(9600, SERIAL_8N1, ARDUINO_RXD, ARDUINO_TXD);
    
    // Initialize Slave B Comm (Always Open)
    SerialSlaveB.begin(38400, SWSERIAL_8N1, SLAVE_B_RX, SLAVE_B_TX);
    
    // Initialize Slave C Comm (Always Open)
    SerialSlaveC.begin(38400, SWSERIAL_8N1, SLAVE_C_RX, SLAVE_C_TX);
    
    // Initialize Dist Buffers with NAN
    for (int i = 0; i < FILTER_WINDOW_SIZE; i++) {
        distBuffer_A[i] = NAN;
        distBuffer_B[i] = NAN;
        distBuffer_C[i] = NAN;
    }
    
    // Initialize DW3000
    spiBegin(PIN_IRQ, PIN_RST);
    spiSelect(PIN_SS);
    delay(2);

    while (!dwt_checkidlerc()) {
        UART_puts("IDLE FAILED\r\n");
        while (1);
    }

    if (dwt_initialise(DWT_DW_INIT) == DWT_ERROR) {
        UART_puts("INIT FAILED\r\n");
        while (1);
    }

    dwt_setleds(DWT_LEDS_ENABLE | DWT_LEDS_INIT_BLINK);

    if (dwt_configure(&config)) {
        UART_puts("CONFIG FAILED\r\n");
        while (1);
    }

    dwt_configuretxrf(&txconfig_options);
    dwt_setrxantennadelay(RX_ANT_DLY);
    dwt_settxantennadelay(TX_ANT_DLY);
    dwt_setrxaftertxdelay(POLL_TX_TO_RESP_RX_DLY_UUS);
    dwt_setrxtimeout(RESP_RX_TIMEOUT_UUS);
    dwt_setlnapamode(DWT_LNA_ENABLE | DWT_PA_ENABLE);
    
    Serial.println("DW3000 initialized");
    Serial.print("SPI SS Pin: GPIO ");
    Serial.println(PIN_SS);
    
    // Connect to WiFi
    Serial.print("Connecting to WiFi: ");
    Serial.println(ssid);
    
    WiFi.disconnect(true);
    WiFi.mode(WIFI_STA);

    // TODO: Select correct connection method
    // WiFi.begin(ssid, password);  // Standard WPA2
    WiFi.begin(ssid, WPA2_AUTH_PEAP, eap_identity, eap_identity, eap_password); // WPA2 Enterprise

    int retries = 0;
    while (WiFi.status() != WL_CONNECTED && retries < 60) {
        delay(500);
        Serial.print(".");
        retries++;
    }
    
    if (WiFi.status() == WL_CONNECTED) {
        Serial.println("\nWiFi connected!");
        Serial.print("IP: ");
        Serial.println(WiFi.localIP());
        
        // Connect WebSocket
        webSocket.begin(ws_host, ws_port, "/");
        webSocket.onEvent(webSocketEvent);
        webSocket.setReconnectInterval(3000);
        Serial.println("WebSocket client started");
    } else {
        Serial.println("\nWiFi connection failed!");
    }
    
    Serial.println("Anchor Master ready (Personal AP version).");
    Serial.println("Slave B: TX=GPIO12, RX=GPIO13");
    Serial.println("Slave C: TX=GPIO21, RX=GPIO22");
}

// =================================================================================
//                                    LOOP
// =================================================================================
void loop() {
    // Handle WebSocket
    webSocket.loop();
    
    // Ranging Loop
    unsigned long currentTime = millis();
    if (currentTime - lastRangingTime >= RANGING_INTERVAL_MS) {
        lastRangingTime = currentTime;
        
        // TDMA Sequence: A -> B -> C
        // Step 1: Anchor A Local Ranging
        double raw_d_A = performLocalRanging();
        float valid_d_A = hampelFilter(raw_d_A, distBuffer_A, FILTER_WINDOW_SIZE);

        if (!isnan(valid_d_A)) {
            if (!kf_initialized_A) {
                kf_A.setEstimate(valid_d_A); // Fast convergence
                kf_initialized_A = true;
            }
            current_d_A = kf_A.updateEstimate(valid_d_A);
        }
        
        delay(5);
        
        // Step 2: Request from Anchor B
        float raw_d_B = requestSlaveB();
        float valid_d_B = hampelFilter(raw_d_B, distBuffer_B, FILTER_WINDOW_SIZE);

        if (!isnan(valid_d_B)) {
            if (!kf_initialized_B) {
                kf_B.setEstimate(valid_d_B);
                kf_initialized_B = true;
            }
            current_d_B = kf_B.updateEstimate(valid_d_B);
        }     

        delay(5);
        
        // Step 3: Request from Anchor C
        float raw_d_C = requestSlaveC();
        float valid_d_C = hampelFilter(raw_d_C, distBuffer_C, FILTER_WINDOW_SIZE);

        if (!isnan(valid_d_C)) {
            if (!kf_initialized_C) {
                kf_C.setEstimate(valid_d_C);
                kf_initialized_C = true;
            }
            current_d_C = kf_C.updateEstimate(valid_d_C);
        }

        // Update Circular Buffer Index
        bufferIndex = (bufferIndex + 1) % FILTER_WINDOW_SIZE;
        if (bufferIndex == 0) bufferFilled = true;
        
        // Send data to Laptop (only in Auto mode)
        if (currentMode == MODE_AUTO_FOLLOW) {
            sendDistancesToLaptop();
        }
        
        // Debug Output
        // Serial.print("Distances: A=");
        // Serial.print(current_d_A, 3);
        // Serial.print(" B=");
        // Serial.print(current_d_B, 3);
        // Serial.print(" C=");
        // Serial.println(current_d_C, 3);
    }
    
    // Handle feedback from Arduino (optional)
    if (SerialArduino.available()) {
        String feedback = SerialArduino.readStringUntil('\n');
        Serial.print("Arduino feedback: ");
        Serial.println(feedback);
    }
}

// =================================================================================
//                         ANCHOR A RANGING (LOCAL)
// =================================================================================
double performLocalRanging() {
    tx_poll_msg[ALL_MSG_SN_IDX] = frame_seq_nb;
    dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_TXFRS_BIT_MASK);
    dwt_writetxdata(sizeof(tx_poll_msg), tx_poll_msg, 0);
    dwt_writetxfctrl(sizeof(tx_poll_msg), 0, 1);
    dwt_starttx(DWT_START_TX_IMMEDIATE | DWT_RESPONSE_EXPECTED);

    while (!((status_reg = dwt_read32bitreg(SYS_STATUS_ID)) & (SYS_STATUS_RXFCG_BIT_MASK | SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR)))
    { };

    frame_seq_nb++;

    if (status_reg & SYS_STATUS_RXFCG_BIT_MASK) {
        uint32_t frame_len;
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_RXFCG_BIT_MASK);
        frame_len = dwt_read32bitreg(RX_FINFO_ID) & RXFLEN_MASK;
        
        if (frame_len <= sizeof(rx_buffer)) {
            dwt_readrxdata(rx_buffer, frame_len, 0);
            rx_buffer[ALL_MSG_SN_IDX] = 0;
            
            if (memcmp(rx_buffer, rx_resp_msg, ALL_MSG_COMMON_LEN) == 0) {
                uint32_t poll_tx_ts, resp_rx_ts, poll_rx_ts, resp_tx_ts;
                int32_t rtd_init, rtd_resp;
                float clockOffsetRatio;

                poll_tx_ts = dwt_readtxtimestamplo32();
                resp_rx_ts = dwt_readrxtimestamplo32();
                clockOffsetRatio = ((float)dwt_readclockoffset()) / (uint32_t)(1<<26);
                
                resp_msg_get_ts(&rx_buffer[RESP_MSG_POLL_RX_TS_IDX], &poll_rx_ts);
                resp_msg_get_ts(&rx_buffer[RESP_MSG_RESP_TX_TS_IDX], &resp_tx_ts);

                rtd_init = resp_rx_ts - poll_tx_ts;
                rtd_resp = resp_tx_ts - poll_rx_ts;

                double tof = ((rtd_init - rtd_resp * (1 - clockOffsetRatio)) / 2.0) * DWT_TIME_UNITS;
                return tof * SPEED_OF_LIGHT;
            }
        }
    } else {
        dwt_write32bitreg(SYS_STATUS_ID, SYS_STATUS_ALL_RX_TO | SYS_STATUS_ALL_RX_ERR);
    }

    return NAN;
}

// =================================================================================
//                         SLAVE B/C REQUEST HANDLERS
// =================================================================================
float requestSlaveB() {
    return requestSlaveDistance(SerialSlaveB);
}

float requestSlaveC() {
    return requestSlaveDistance(SerialSlaveC);
}

float requestSlaveDistance(Stream &serialPort) {
    // 1. Clear Buffer 
    while (serialPort.available()) serialPort.read();
    
    // 2. Send Request Trigger
    serialPort.println("R");
    
    // 3. Wait for Response (Timeout: 100ms)
    unsigned long startTime = millis();
    String response = "";
    
    while (millis() - startTime < 100) {
        if (serialPort.available()) {
            char c = serialPort.read();
            if (c == '\n') break;
            response += c;
        }
    }
    
    // 4. Parse Response ("D:1.234")
    if (response.startsWith("D:")) {
        String distStr = response.substring(2);
        distStr.trim();
        if (distStr == "NaN") return NAN;
        return distStr.toFloat();
    }
    
    return NAN;
}

// ===================================================================
//                    Hampel Filter (Outlier Rejection)
// ===================================================================
/*
 * Computes Median Absolute Deviation (MAD) to identify and replace outliers.
 * Steps:
 * 1. Compute Median of the window.
 * 2. Compute deviations from Median.
 * 3. Calculate MAD * 1.4826 (Gaussian scale factor).
 * 4. If |Value - Median| > Threshold * MAD, replace with Median.
 */
float hampelFilter(float newValue, float* buffer, int size) {
    buffer[bufferIndex] = newValue;
    
    // Not enough data yet
    if (!bufferFilled && bufferIndex < size - 1) {
        return newValue;
    }
    
    // Extract valid data for sorting
    float sorted[FILTER_WINDOW_SIZE];
    int validCount = 0;
    
    for (int i = 0; i < size; i++) {
        if (!isnan(buffer[i])) {
            sorted[validCount++] = buffer[i];
        }
    }
    
    if (validCount == 0) return NAN;
    if (validCount == 1) return sorted[0];
    
    // Sort
    for (int i = 0; i < validCount - 1; i++) {
        for (int j = i + 1; j < validCount; j++) {
            if (sorted[i] > sorted[j]) {
                float temp = sorted[i];
                sorted[i] = sorted[j];
                sorted[j] = temp;
            }
        }
    }
    
    float median = sorted[validCount / 2];
    
    // Compute MAD (Median Absolute Deviation)
    float deviations[FILTER_WINDOW_SIZE];
    for (int i = 0; i < validCount; i++) {
        deviations[i] = fabs(sorted[i] - median);
    }
    
    // Sort deviations
    for (int i = 0; i < validCount - 1; i++) {
        for (int j = i + 1; j < validCount; j++) {
            if (deviations[i] > deviations[j]) {
                float temp = deviations[i];
                deviations[i] = deviations[j];
                deviations[j] = temp;
            }
        }
    }
    
    float mad = deviations[validCount / 2] * 1.4826;  // Scale factor for normal distribution
    
    // Check Threshold
    if (!isnan(newValue) && mad > 0.001) {
        if (fabs(newValue - median) > HAMPEL_THRESHOLD * mad) {
            return median;  // Outlier detected, return median
        }
    }
    
    return newValue;
}

// =================================================================================
//                         DATA TRANSMISSION
// =================================================================================
void sendDistancesToLaptop() {
    if (webSocket.isConnected()) {
        // Format: {"type":"distances","d_A":1.23,"d_B":1.45,"d_C":1.67}
        String json = "{\"type\":\"distances\"";
        
        json += ",\"d_A\":";
        if (isnan(current_d_A)) json += "null";
        else json += String(current_d_A, 3);
        
        json += ",\"d_B\":";
        if (isnan(current_d_B)) json += "null";
        else json += String(current_d_B, 3);
        
        json += ",\"d_C\":";
        if (isnan(current_d_C)) json += "null";
        else json += String(current_d_C, 3);
        
        json += "}";
        
        webSocket.sendTXT(json);
    }
}
