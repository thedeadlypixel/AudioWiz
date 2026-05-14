#include <M5Cardputer.h>
#include <arduinoFFT.h>
#include <SD.h>
#include <SPIFFS.h>
#include <SPI.h>

#define SAMPLES 256
#define SAMPLE_RATE 17000

int16_t raw_samples[SAMPLES];
M5Canvas sprite(&M5.Display);

float vReal[SAMPLES];
float vImag[SAMPLES];
ArduinoFFT<float> FFT = ArduinoFFT<float>(vReal, vImag, SAMPLES, SAMPLE_RATE);

float peaks[30];
float linePeaks[1];
float pulsePeak = 0;
float burstPeak = 0;
float wavesPeaks[6];
bool goToVisualizer = false;

int bpm = 90;
const int timeSigBeats[] = {2, 3, 4, 5, 6};
const char* timeSigLabels[] = {"2/4", "3/4", "4/4", "5/4", "6/8"};
const int timeSigCount = 5;
int timeSigIdx = 2;
int timeSig = 4;
bool metronomeRunning = false;
unsigned long lastBeatTime = 0;
int beatCount = 0;
unsigned long oscBaseTime = 0; // base time for smooth phase-based pendulum

struct Particle {
    float angle;
    float dist;
    float speed;
};

Particle particles[50];

enum AppState { SPLASH, MENU, VISUALIZER, METRONOME, RECORDER, ABOUT };
AppState appState = SPLASH;
int menuSelection = 0;
bool showLine = false;
bool showPulse = false;
bool showBurst = false;
bool showRadar = false;
bool showWaves = false;
bool showRain = false;
bool showDrift = false;
bool showTunnel = false;
bool showGalaxy = false;
float wavesOffsets[6] = {0, 0, 0, 0, 0, 0};
float radarAngle = 0;
float radarBlips[360];
float radarFreqs[360];
float radarGridPulse = 0;

#define MAX_DROPS 80
float dropX[MAX_DROPS];
float dropY[MAX_DROPS];
float dropSpeed[MAX_DROPS];
float dropLen[MAX_DROPS];
uint8_t dropBright[MAX_DROPS];
bool dropActive[MAX_DROPS];

#define MAX_DRIFT 60
float driftX[MAX_DRIFT];
float driftY[MAX_DRIFT];
float driftSpeed[MAX_DRIFT];
uint8_t driftBright[MAX_DRIFT];
bool driftFromLeft[MAX_DRIFT];
bool driftActive[MAX_DRIFT];

#define TUNNEL_DEPTH 18
float tunnelZ[TUNNEL_DEPTH];

#define GALAXY_STARS 120
float starAngle[GALAXY_STARS];
float starRadius[GALAXY_STARS];
float starSpeed[GALAXY_STARS];
float starTwinkle[GALAXY_STARS];

// Recorder constants and variables
#define SD_SPI_SCK_PIN  40
#define SD_SPI_MISO_PIN 39
#define SD_SPI_MOSI_PIN 14
#define SD_SPI_CS_PIN   12
#define MAX_RECORDINGS  10
#define RECORD_TIME_MS  5000   // 5 seconds is the safe limit for internal SRAM
#define RECORD_SAMPLERATE 8000 // 8kHz is more stable for internal I2S clocks
#define RECORD_SAMPLES 256     // Reduced buffer size for faster response

bool sdCardPresent = false;
bool isRecording = false;
bool discardFirstBuffer = false; // Flag to clear stale I2S samples
bool isPlaying = false;
unsigned long recordStartTime = 0;
unsigned long playbackStartTime = 0;
int currentRecording = 0;
int totalRecordings = 0;
String recordingFiles[MAX_RECORDINGS];
int16_t* playbackData = nullptr;
size_t playbackDataSize = 0;
size_t playbackPosition = 0;
int loadedRecordingIdx = -1; // Tracks which recording is loaded in playbackData

int16_t recordBuffer[RECORD_SAMPLES];
int16_t prevWaveform[RECORD_SAMPLES];
static int16_t* recordData = nullptr;
static size_t recordDataSize = 0;
static size_t recordDataIndex = 0;

// In-memory recording storage for listen-only mode
#define MAX_MEM_RECORDINGS 3
#define MEM_RECORDING_SIZE 40000  // 5 seconds at 8kHz

struct MemRecording {
    int16_t* data;
    size_t size;
    bool valid;
    char name[20];
};

MemRecording memRecordings[MAX_MEM_RECORDINGS];
int currentMemRecording = 0;
int totalMemRecordings = 0;

// Recording completion notification
unsigned long recordingCompleteTime = 0;
bool showRecordingComplete = false;
static bool wasInRecorder = false;
static bool wasInMetronome = false;
static bool sdLoadFailed = false;
static bool showMemFull = false;
static unsigned long memFullTime = 0;
static bool showAudioDeleted = false;
static unsigned long audioDeletedTime = 0;
#define SD_TIMEOUT_MS 300

// Function declarations for recorder
void scanRecordings();
bool saveRecordingToSD();
void loadRecordingFromSD(int index);
void initMemRecordings();
bool saveToMemRecording();
void loadFromMemRecording(int index);
void deleteMemRecording(int index);
void drawRecordingVisualizer();
void drawEnhancedRecorderInterface();
void drawAudioTimeline(int16_t* data, size_t size, int x, int y, int w, int h, int pos = -1);
bool sdBeginWithTimeout();
void freeRecordBuffer();
bool ensureRecordBuffer();

// Helper function for color blending (alpha blend)
uint16_t blendColor(uint16_t color1, uint16_t color2, uint8_t alpha) {
    if (alpha == 0) return color2;
    if (alpha == 255) return color1;
    
    uint32_t r1 = (color1 >> 11) & 0x1F;
    uint32_t g1 = (color1 >> 5) & 0x3F;
    uint32_t b1 = color1 & 0x1F;
    
    uint32_t r2 = (color2 >> 11) & 0x1F;
    uint32_t g2 = (color2 >> 5) & 0x3F;
    uint32_t b2 = color2 & 0x1F;
    
    uint32_t r = (r1 * alpha + r2 * (255 - alpha)) / 255;
    uint32_t g = (g1 * alpha + g2 * (255 - alpha)) / 255;
    uint32_t b = (b1 * alpha + b2 * (255 - alpha)) / 255;
    
    return (uint16_t)((r << 11) | (g << 5) | b);
}

void configureMic(uint32_t sampleRate = RECORD_SAMPLERATE) {
    auto cfg = M5Cardputer.Mic.config();
    cfg.magnification = 32;  // Ultra-low magnification for maximum silence
    cfg.noise_filter_level = 2; // Reduced from 3 to improve recording start response
    cfg.sample_rate = sampleRate;
    M5Cardputer.Mic.config(cfg);
    M5Cardputer.Mic.begin();
    
    M5Cardputer.Speaker.setVolume(255);
}

bool sdBeginWithTimeout() {
    SPI.begin(SD_SPI_SCK_PIN, SD_SPI_MISO_PIN, SD_SPI_MOSI_PIN, SD_SPI_CS_PIN);
    unsigned long start = millis();
    bool result = SD.begin(SD_SPI_CS_PIN, SPI, 25000000);
    if (!result) {
        Serial.println("SD init failed or timeout");
    }
    return result;
}

void initSDCard() {
    sdCardPresent = sdBeginWithTimeout();
    if (sdCardPresent) {
        scanRecordings();
    }
}

void scanRecordings() {
    Serial.println("Scanning for recordings...");
    totalRecordings = 0;
    sdLoadFailed = false;
    
    if (!sdCardPresent) {
        Serial.println("No SD card present");
        return;
    }
    
    unsigned long opStart = millis();
    File root = SD.open("/");
    if (!root) {
        Serial.println("Failed to open root directory");
        sdCardPresent = false;
        return;
    }
    
    Serial.println("Opened root directory, scanning files...");
    
    File file = root.openNextFile();
    while (file && totalRecordings < MAX_RECORDINGS) {
        if (millis() - opStart > SD_TIMEOUT_MS * 2) {
            Serial.println("SD scan timeout");
            file.close();
            root.close();
            sdCardPresent = false;
            return;
        }
        String filename = file.name();
        Serial.print("Found file: ");
        Serial.println(filename);
        
        String lowerName = filename;
        lowerName.toLowerCase();
        if (lowerName.endsWith(".raw")) {
            if (!filename.startsWith("/")) {
                filename = "/" + filename;
            }
            recordingFiles[totalRecordings] = filename;
            Serial.print("Added recording #");
            Serial.print(totalRecordings + 1);
            Serial.print(": ");
            Serial.println(filename);
            totalRecordings++;
        }
        file.close();
        file = root.openNextFile();
    }
    
    root.close();
    
    Serial.print("Scan complete. Found ");
    Serial.print(totalRecordings);
    Serial.println(" recordings");
}

bool saveRecordingToSD() {
    if (!sdCardPresent || recordDataIndex == 0 || !recordData) {
        Serial.println("saveRecordingToSD: Cannot save - missing data or SD card");
        return false;
    }
    
    String filename = "/REC_" + String(millis()) + ".raw";
    Serial.print("Saving recording to: ");
    Serial.println(filename);
    
    unsigned long opStart = millis();
    File file = SD.open(filename.c_str(), FILE_WRITE);
    if (file) {
        size_t bytesToWrite = recordDataIndex * sizeof(int16_t);
        size_t bytesWritten = 0;
        
        // Write with timeout
        uint8_t* buf = (uint8_t*)recordData;
        size_t remaining = bytesToWrite;
        while (remaining > 0) {
            if (millis() - opStart > SD_TIMEOUT_MS * 2) {
                Serial.println("SD write timeout");
                file.close();
                SD.remove(filename.c_str());
                sdCardPresent = false;
                return false;
            }
            size_t chunk = file.write(buf, remaining);
            if (chunk == 0) break;
            bytesWritten += chunk;
            buf += chunk;
            remaining -= chunk;
        }
        file.close();
        
        Serial.print("Bytes written: ");
        Serial.print(bytesWritten);
        Serial.print(" of ");
        Serial.println(bytesToWrite);
        
        if (bytesWritten == bytesToWrite) {
            Serial.println("Recording saved successfully");
            if (totalRecordings < MAX_RECORDINGS) {
                recordingFiles[totalRecordings] = filename;
                totalRecordings++;
                Serial.print("Added to list: ");
                Serial.println(filename);
            }
            return true;
        } else {
            Serial.println("Recording save failed - incomplete write");
            SD.remove(filename.c_str());
            sdCardPresent = false;
            return false;
        }
    } else {
        Serial.println("Failed to open file for writing");
        sdCardPresent = false;
        return false;
    }
}

void loadRecordingFromSD(int index) {
    if (!sdCardPresent || index >= totalRecordings) {
        Serial.println("loadRecordingFromSD: invalid state (no SD or bad index)");
        return;
    }
    
    String path = recordingFiles[index];
    Serial.print("loadRecordingFromSD: opening ");
    Serial.println(path);
    
    unsigned long opStart = millis();
    File file = SD.open(path.c_str());
    if (file) {
        size_t fileSize = file.size();
        Serial.print("File size: ");
        Serial.println(fileSize);
        
        if (fileSize == 0 || fileSize > 1024 * 1024) {
            Serial.println("File size out of range, skipping");
            file.close();
            return;
        }
        
        if (playbackData) free(playbackData);
        playbackData = (int16_t*)malloc(fileSize);
        if (playbackData) {
            size_t bytesRead = 0;
            uint8_t* buf = (uint8_t*)playbackData;
            size_t remaining = fileSize;
            while (remaining > 0) {
                if (millis() - opStart > SD_TIMEOUT_MS) {
                    Serial.println("SD read timeout");
                    break;
                }
                size_t chunk = file.read(buf, remaining);
                if (chunk == 0) break;
                bytesRead += chunk;
                buf += chunk;
                remaining -= chunk;
            }
            
            if (bytesRead == fileSize) {
                playbackDataSize = fileSize / sizeof(int16_t);
                playbackPosition = 0;
                sdLoadFailed = false;
                Serial.println("Recording loaded successfully");
            } else {
                Serial.print("Read mismatch: ");
                Serial.print(bytesRead);
                Serial.print(" of ");
                Serial.println(fileSize);
                free(playbackData);
                playbackData = nullptr;
                playbackDataSize = 0;
                loadedRecordingIdx = -1;
                sdLoadFailed = true;
            }
        }
        file.close();
    } else {
        Serial.println("Failed to open file for reading");
        sdCardPresent = false;
    }
}

void freeRecordBuffer() {
    if (recordData) {
        free(recordData);
        recordData = nullptr;
        recordDataSize = 0;
        recordDataIndex = 0;
        Serial.println("Record buffer freed");
    }
}

bool ensureRecordBuffer() {
    if (recordData && recordDataSize > 0) return true;
    size_t bufferSize = (RECORD_TIME_MS * RECORD_SAMPLERATE) / 1000;
    recordData = (int16_t*)malloc(bufferSize * sizeof(int16_t));
    if (recordData) {
        recordDataSize = bufferSize;
        recordDataIndex = 0;
        Serial.print("Record buffer re-allocated: ");
        Serial.print(bufferSize * sizeof(int16_t));
        Serial.println(" bytes");
        return true;
    }
    Serial.println("Record buffer re-allocation FAILED!");
    recordDataSize = 0;
    return false;
}

void initMemRecordings() {
    for (int i = 0; i < MAX_MEM_RECORDINGS; i++) {
        memRecordings[i].data = nullptr;
        memRecordings[i].size = 0;
        memRecordings[i].valid = false;
        strcpy(memRecordings[i].name, "");
    }
    currentMemRecording = 0;
    totalMemRecordings = 0;
}

bool saveToMemRecording() {
    if (recordDataIndex == 0 || !recordData) return false;
    
    // Find first empty slot
    int slot = -1;
    for (int i = 0; i < MAX_MEM_RECORDINGS; i++) {
        if (!memRecordings[i].valid) {
            slot = i;
            break;
        }
    }
    
    // If no empty slot, overwrite oldest
    if (slot == -1) {
        slot = 0; // Always overwrite slot 0 when full
        if (memRecordings[slot].data) {
            free(memRecordings[slot].data);
            memRecordings[slot].data = nullptr;
        }
    }
    
    // Take ownership of recordData instead of copying (saves 80KB)
    memRecordings[slot].data = recordData;
    memRecordings[slot].size = recordDataIndex;
    memRecordings[slot].valid = true;
    snprintf(memRecordings[slot].name, sizeof(memRecordings[slot].name), "MEM_%d", slot + 1);
    recordData = nullptr;
    recordDataSize = 0;
    recordDataIndex = 0;
    
    if (slot >= totalMemRecordings) {
        totalMemRecordings = slot + 1;
    }
    
    Serial.print("Saved memory recording: ");
    Serial.println(memRecordings[slot].name);
    return true;
}

void loadFromMemRecording(int index) {
    if (index >= totalMemRecordings || !memRecordings[index].valid) return;
    playbackData = memRecordings[index].data;
    playbackDataSize = memRecordings[index].size;
    playbackPosition = 0;
    Serial.print("Loaded memory recording: ");
    Serial.println(memRecordings[index].name);
}

void deleteMemRecording(int index) {
    if (index >= totalMemRecordings || !memRecordings[index].valid) return;
    
    if (memRecordings[index].data) {
        free(memRecordings[index].data);
        memRecordings[index].data = nullptr;
    }
    memRecordings[index].size = 0;
    memRecordings[index].valid = false;
    strcpy(memRecordings[index].name, "");
    
    // Update total count
    totalMemRecordings = 0;
    for (int i = 0; i < MAX_MEM_RECORDINGS; i++) {
        if (memRecordings[i].valid) {
            totalMemRecordings = i + 1;
        }
    }
    
    Serial.print("Deleted memory recording #");
    Serial.println(index + 1);
}

// New timeline visualization function
void drawAudioTimeline(int16_t* audioData, size_t dataSize, int x, int y, int width, int height, int playbackPosition) {
    if (!audioData || dataSize == 0) return;
    
    // Draw timeline background
    sprite.drawRect(x, y, width, height, TFT_DARKGREY);
    sprite.fillRect(x + 1, y + 1, width - 2, height - 2, TFT_BLACK);
    
    // Calculate samples per pixel
    float samplesPerPixel = (float)dataSize / (width - 4);
    int centerY = y + height / 2;
    
    // Draw waveform
    for (int px = 2; px < width - 2; px++) {
        int startSample = (int)((px - 2) * samplesPerPixel);
        int endSample = (int)((px - 1) * samplesPerPixel);
        if (endSample >= dataSize) endSample = dataSize - 1;
        
        // Find min/max in this pixel range
        int16_t minVal = audioData[startSample];
        int16_t maxVal = audioData[startSample];
        
        for (int s = startSample + 1; s <= endSample; s++) {
            if (audioData[s] < minVal) minVal = audioData[s];
            if (audioData[s] > maxVal) maxVal = audioData[s];
        }
        
        // Scale to fit height
        int minY = centerY - (maxVal * (height - 4)) / 65536;
        int maxY = centerY - (minVal * (height - 4)) / 65536;
        
        // Constrain to bounds
        if (minY < y + 2) minY = y + 2;
        if (maxY < y + 2) maxY = y + 2;
        if (minY > y + height - 3) minY = y + height - 3;
        if (maxY > y + height - 3) maxY = y + height - 3;
        
        // Draw waveform line
        if (minY <= maxY) {
            sprite.drawFastVLine(x + px, minY, maxY - minY + 1, TFT_ORANGE);
        }
    }
    
    // Draw playback position indicator if specified
    if (playbackPosition >= 0 && playbackPosition < dataSize) {
        int playX = x + 2 + (int)((playbackPosition / (float)dataSize) * (width - 4));
        sprite.drawFastVLine(playX, y, height, TFT_RED);
        sprite.drawPixel(playX - 1, y + 1, TFT_RED);
        sprite.drawPixel(playX + 1, y + 1, TFT_RED);
        sprite.drawPixel(playX - 1, y + height - 2, TFT_RED);
        sprite.drawPixel(playX + 1, y + height - 2, TFT_RED);
    }
}

// Enhanced recording interface with timeline
void drawEnhancedRecorderInterface() {
    sprite.fillScreen(TFT_BLACK);
    
    int dw = sprite.width();
    int dh = sprite.height();
    int cx = dw / 2;
    
    // Title - Left aligned to make room for SD status
    sprite.setTextSize(2);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
    sprite.setTextColor(TFT_ORANGE, TFT_BLACK);
    sprite.drawString("RECORDER", 10, 15);
    
    // SD Card status - Right aligned on the same line as Title
    sprite.setTextSize(1);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_right);
    if (sdCardPresent) {
        sprite.setTextColor(TFT_GREEN, TFT_BLACK);
        char sdStr[16];
        sprintf(sdStr, "SD CARD - %02d", totalRecordings);
        sprite.drawString(sdStr, dw - 10, 15);
    } else {
        sprite.setTextColor(TFT_YELLOW, TFT_BLACK);
        sprite.drawString("NO SD CARD", dw - 10, 15);
    }
    
    // Reset datum for other elements
    sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
    
    // Recording/Playback with timeline
    if (isRecording) {
        // Recording visualizer
        drawRecordingVisualizer();
        
        // Status Area - Fixed Y at 40
        sprite.setTextSize(1.5);
        if ((millis() / 500) & 1) sprite.fillCircle(cx - 18, 40, 6, TFT_RED);
        sprite.setTextColor(TFT_RED, TFT_BLACK);
        sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
        sprite.drawString("REC", cx - 2, 40);
        sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
        
        // Timer Area - Fixed Y at 75
        unsigned long elapsed = millis() - recordStartTime;
        int seconds = elapsed / 1000;
        int tenths = (elapsed % 1000) / 100;
        char timerStr[15];
        sprintf(timerStr, "%d.%d / %d.0s", seconds, tenths, RECORD_TIME_MS / 1000);
        sprite.setTextSize(1.5);
        sprite.setTextColor(TFT_WHITE, TFT_BLACK);
        sprite.drawString(timerStr, cx, 75);
        
        // Progress Bar Area - Fixed Y at 95
        int progressWidth = 120;
        int progressHeight = 6;
        int progressX = (dw - progressWidth) / 2;
        int progressY = 95;
        
        sprite.drawRect(progressX, progressY, progressWidth, progressHeight, TFT_WHITE);
        int filledWidth = (int)((float)elapsed / RECORD_TIME_MS * progressWidth);
        if (filledWidth > progressWidth) filledWidth = progressWidth;
        if (filledWidth > 0) {
            sprite.fillRect(progressX, progressY, filledWidth, progressHeight, TFT_RED);
        }
        
    } else if (isPlaying && playbackData && playbackDataSize > 0) {
        // Status Area - Fixed Y at 40
        sprite.setTextSize(1.5);
        if ((millis() / 500) & 1) sprite.fillCircle(cx - 38, 40, 6, TFT_GREEN);
        sprite.setTextColor(TFT_GREEN, TFT_BLACK);
        sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
        sprite.drawString("PLAYING", cx - 22, 40);
        sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
        
        // Timeline Area - Fixed Y at 55
        int timelineY = 55;
        int timelineHeight = 35;
        drawAudioTimeline(playbackData, playbackDataSize, 10, timelineY, dw - 20, timelineHeight, playbackPosition);
        
        // Details Area - Fixed Y at 100
        int secondsPlayed = (playbackPosition / RECORD_SAMPLERATE);
        int totalSeconds = (playbackDataSize / RECORD_SAMPLERATE);
        char progressStr[25];
        sprintf(progressStr, "%02d:%02d / %02d:%02d", 
                secondsPlayed / 60, secondsPlayed % 60,
                totalSeconds / 60, totalSeconds % 60);
        sprite.setTextSize(1.5);
        sprite.setTextColor(TFT_WHITE, TFT_BLACK);
        sprite.drawString(progressStr, cx, 100);
        
    } else {
        // Recording selection with timeline preview
        if ((sdCardPresent && totalRecordings > 0) || (!sdCardPresent && totalMemRecordings > 0)) {
            int currentIndex = sdCardPresent ? currentRecording : currentMemRecording;
            int totalCount = sdCardPresent ? totalRecordings : totalMemRecordings;
            
            // Status Area - Fixed Y at 40
            sprite.setTextSize(1.5);
            sprite.setTextColor(TFT_WHITE, TFT_BLACK);
            String currentName = sdCardPresent ? 
                recordingFiles[currentIndex] : 
                String(memRecordings[currentIndex].name);
            // Strip .raw extension for cleaner display
            if (currentName.endsWith(".raw")) {
                currentName = currentName.substring(0, currentName.length() - 4);
            }
            if (currentName.startsWith("/")) {
                currentName = currentName.substring(1);
            }
            char numPrefix[8];
            sprintf(numPrefix, "%02d - ", currentIndex + 1);
            currentName = String(numPrefix) + currentName;
            if (currentName.length() > 22) {
                currentName = currentName.substring(0, 19) + "...";
            }
            sprite.drawString(currentName, cx, 38);
            
            // Timeline Area - Fixed Y at 55
            int timelineY = 55;
            int timelineHeight = 35;
            
            if (playbackData && playbackDataSize > 0 && currentIndex == loadedRecordingIdx) {
                drawAudioTimeline(playbackData, playbackDataSize, 10, timelineY, dw - 20, timelineHeight);
            } else if (sdLoadFailed) {
                sprite.setTextSize(1);
                sprite.setTextColor(TFT_RED, TFT_BLACK);
                sprite.drawString("SD READ ERROR", cx, timelineY + timelineHeight / 2);
            } else if (currentIndex != loadedRecordingIdx || !playbackData) {
                sprite.setTextSize(1);
                sprite.setTextColor(TFT_DARKGREY, TFT_BLACK);
                sprite.drawString("-- LOADING --", cx, timelineY + timelineHeight / 2);
            }
            
            // Details Area - Fixed Y at 100
            int duration = (playbackDataSize > 0) ? (playbackDataSize / RECORD_SAMPLERATE) : 0;
            char timeStr[30];
            sprintf(timeStr, "%d:%02d - (%d/%d)",
                    duration / 60, duration % 60,
                    currentIndex + 1, totalCount);
            sprite.setTextSize(1.5);
            sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
            int navX = cx - 82;
            sprite.setTextColor(TFT_GREEN, TFT_BLACK);
            sprite.drawString("^", navX, 100); navX += 9;
            sprite.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
            sprite.drawString("W", navX, 100); navX += 10;
            sprite.drawString("/", navX, 100); navX += 10;
            sprite.setTextColor(TFT_GREEN, TFT_BLACK);
            sprite.drawString("v", navX, 100); navX += 9;
            sprite.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
            sprite.drawString("S", navX, 100); navX += 12;
            sprite.drawString("- " + String(timeStr), navX, 100);
            sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
            
        } else {
            if (sdCardPresent) {
                sprite.setTextSize(1.5);
                sprite.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
                sprite.drawString("NO RECORDINGS", cx, 55);
                sprite.setTextSize(1.2);
                uint16_t blinkColor = (millis() / 500) & 1 ? TFT_WHITE : 0x2104;
                sprite.setTextColor(blinkColor, TFT_BLACK);
                sprite.drawString("PRESS ENTER TO RECORD", cx, 80);
            } else if (totalMemRecordings >= MAX_MEM_RECORDINGS) {
                sprite.setTextSize(1.5);
                sprite.setTextColor(TFT_RED, TFT_BLACK);
                sprite.drawString("MEMORY FULL", cx, 65);
            } else {
                sprite.setTextSize(1.5);
                sprite.setTextColor(TFT_YELLOW, TFT_BLACK);
                sprite.drawString("LISTEN-ONLY MODE", cx, 55);
                sprite.setTextSize(1.2);
                uint16_t blinkColor = (millis() / 500) & 1 ? TFT_WHITE : 0x2104;
                sprite.setTextColor(blinkColor, TFT_BLACK);
                sprite.drawString("PRESS ENTER TO RECORD", cx, 80);
            }
        }
    }
    
    // Notification
    if (showRecordingComplete && (millis() - recordingCompleteTime < 2000)) {
        sprite.setTextSize(1);
        sprite.setTextColor(TFT_GREEN, TFT_BLACK);
        sprite.drawString("RECORDING SAVED!", cx, dh - 20);
    }
    if (showMemFull && (millis() - memFullTime < 2000)) {
        sprite.setTextSize(1);
        sprite.setTextColor(TFT_RED, TFT_BLACK);
        sprite.drawString("MAX 3 - MEMORY FULL!", cx, dh - 20);
    }
    if (showAudioDeleted && (millis() - audioDeletedTime < 2000)) {
        sprite.setTextSize(1);
        sprite.setTextColor(TFT_YELLOW, TFT_BLACK);
        sprite.drawString("AUDIO DELETED!", cx, dh - 20);
    }
    
    // Consolidated controls in one line to save space
    sprite.setTextSize(1.2);
    sprite.setTextColor(TFT_LIGHTGREY, TFT_BLACK);
    if (isRecording) {
        sprite.setTextColor(TFT_YELLOW, TFT_BLACK);
        sprite.drawString("ENTER:STOP", cx, dh - 8);
    } else if (isPlaying) {
        sprite.setTextColor(TFT_GREEN, TFT_BLACK);
        sprite.drawString("ENTER:STOP | DEL:DELETE", cx, dh - 8);
    } else if ((sdCardPresent && totalRecordings > 0) || (!sdCardPresent && totalMemRecordings > 0)) {
        sprite.setTextColor(TFT_GREEN, TFT_BLACK);
        sprite.drawString("PLAY:ENTER | REC:R | EXIT:DEL", cx, dh - 8);
    } else if (!sdCardPresent && totalMemRecordings >= MAX_MEM_RECORDINGS) {
        sprite.setTextColor(TFT_RED, TFT_BLACK);
        sprite.drawString("MEM FULL | DEL:EXIT", cx, dh - 8);
    } else {
        sprite.setTextColor(TFT_GREEN, TFT_BLACK);
        sprite.drawString("ENTER:RECORD | EXIT:DEL", cx, dh - 8);
    }
    
    M5Cardputer.Display.startWrite();
    sprite.pushSprite(0, 0);
    M5Cardputer.Display.endWrite();
}

void drawAboutScreen() {
    int dw = sprite.width();
    int dh = sprite.height();
    int cx = dw / 2;
    
    sprite.fillScreen(TFT_BLACK);
    
    // Dotted background for the entire screen
    for (int x = 0; x < dw; x += 6) {
        for (int y = 0; y < dh; y += 6) {
            sprite.drawPixel(x, y, 0x2104); // Very dark grey dots
        }
    }
    
    // Title
    sprite.setTextSize(2);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
    sprite.setTextColor(TFT_RED, TFT_BLACK);
    sprite.drawString("ABOUT", cx, 15);
    sprite.drawLine(10, 28, dw - 10, 28, TFT_DARKGREY);

    // Stylized Logo - DEADLY PIXEL in one line
    int logoY = 55;
    
    sprite.setTextColor(TFT_RED, TFT_BLACK);
    sprite.setTextSize(2.7);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
    sprite.drawString("DEADLY PIXEL", cx, logoY);
    
    // Credits
    sprite.setTextColor(TFT_ORANGE, TFT_BLACK);
    sprite.setTextSize(1.4);
    sprite.drawString("Audio Wiz by Deadly Pixel", cx, 85);
    sprite.drawString("github.com/thedeadlypixel", cx, 105);

    // Back instruction
    sprite.setTextSize(1);
    sprite.setTextColor(TFT_DARKGREY, TFT_BLACK);
    sprite.drawString("PRESS DEL TO GO BACK", cx, dh - 10);

    M5Cardputer.Display.startWrite();
    sprite.pushSprite(0, 0);
    M5Cardputer.Display.endWrite();
}

void drawSplashScreen() {
    M5Cardputer.Display.fillScreen(TFT_BLACK);
    
    M5Cardputer.Display.setTextSize(4);
    M5Cardputer.Display.setTextDatum(m5gfx::textdatum_t::middle_center);
    M5Cardputer.Display.setTextColor(TFT_CYAN, TFT_BLACK);
    M5Cardputer.Display.drawString("AUDIO", 125, 40);
    
    M5Cardputer.Display.setTextSize(5.3);
    M5Cardputer.Display.setTextColor(TFT_MAGENTA, TFT_BLACK);
    M5Cardputer.Display.drawString("WIZ", 125, 80);
    
    M5Cardputer.Display.setTextSize(1.3);
    M5Cardputer.Display.setTextColor(TFT_WHITE, TFT_BLACK);
    M5Cardputer.Display.drawString("PRESS ANY KEY to START", 120, 125);
}

void drawMenu() {
    int dw = sprite.width();
    int dh = sprite.height();
    int cx = dw / 2;
    
    sprite.fillScreen(TFT_BLACK);
    
    sprite.setTextSize(2);
    sprite.setTextColor(TFT_ORANGE, TFT_BLACK);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
    sprite.drawString("SELECT APP", 10, 18);
    
    // About Link (i)
    int aboutX = dw - 20;
    int aboutY = 18;
    if (menuSelection == -1) {
        sprite.fillCircle(aboutX, aboutY, 10, TFT_ORANGE);
        sprite.setTextColor(TFT_BLACK, TFT_ORANGE);
    } else {
        sprite.drawCircle(aboutX, aboutY, 10, TFT_ORANGE);
        sprite.setTextColor(TFT_ORANGE, TFT_BLACK);
    }
    sprite.setTextSize(1.5);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
    sprite.drawString("i", aboutX, aboutY);
    
    sprite.drawLine(10, 32, dw-10, 32, TFT_ORANGE);
    
    const char* items[3] = { "VISUALIZER", "METRONOME", "RECORDER" };
    
    sprite.setTextSize(2);
    for (int i = 0; i < 3; i++) {
        int y = 45 + i * 30;
        
        if (i == menuSelection) {
            sprite.fillRoundRect(8, y - 11, dw - 16, 22, 4, 0x2104);
            sprite.setTextColor(TFT_ORANGE, 0x2104);
            sprite.drawString(items[i], cx, y + 2);
        } else {
            sprite.setTextColor(TFT_DARKGREY, TFT_BLACK);
            sprite.drawString(items[i], cx, y + 2);
        }
    }
    
    sprite.setTextSize(1);
    sprite.setTextColor(TFT_GREEN, TFT_BLACK);
    sprite.drawString("W/S:NAVIGATE | ENTER:SELECT", cx, dh - 10);
    
    M5Cardputer.Display.startWrite();
    sprite.pushSprite(0, 0);
    M5Cardputer.Display.endWrite();
}

void drawBarsViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int barBaseY = dh - 2;
    int maxBarH = 80;
    int numBars = 30;
    int barW = dw / numBars - 1;
    
    sprite.fillScreen(TFT_BLACK);
    sprite.drawLine(0, barBaseY, dw, barBaseY, TFT_RED);
    
    if (M5Cardputer.Mic.isEnabled() && M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) {
        long sum = 0;
        for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
        int16_t offset = sum / SAMPLES;
        
        for (int i = 0; i < SAMPLES; i++) {
            vReal[i] = (float)(raw_samples[i] - offset);
            vImag[i] = 0;
        }
        FFT.windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
        FFT.compute(FFT_FORWARD);
        FFT.complexToMagnitude();
        
        for (int i = 0; i < numBars; i++) {
            int freqIdx = i * 4;
            if (freqIdx >= 128) freqIdx = 127;
            
            float mag = vReal[freqIdx];
            // Ultra-aggressive noise gate
            if (mag < 150) mag = 0;
            
            int barH = (int)(mag * 0.1); // Even lower scaling
            if (barH > maxBarH) barH = maxBarH;
            
            if (barH > peaks[i]) {
                peaks[i] = barH;
            } else {
                peaks[i] -= 8;
                if (peaks[i] < 0) peaks[i] = 0;
            }
            
            int barHeight = (int)peaks[i];
            if (barHeight > 1) {
                int x = i * (barW + 1);
                int y = barBaseY - barHeight;
                
                uint32_t color;
                if (i < 10) color = RED;
                else if (i < 20) color = TFT_YELLOW;
                else color = GREEN;
                
                sprite.fillRect(x, y, barW, barHeight, color);
            }
        }
    }
}

void drawLineViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int centerY = dh / 2;
    int centerX = dw / 2;
    
    sprite.fillScreen(TFT_BLACK);
    sprite.drawLine(0, centerY, dw, centerY, TFT_DARKGREY);
    
    if (!M5Cardputer.Mic.isEnabled()) return;
    if (!M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) return;
    
    long sum = 0;
    for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
    int16_t offset = sum / SAMPLES;
    
    float totalMag = 0;
    for(int i = 0; i < SAMPLES/2; i++) {
        totalMag += abs(raw_samples[i] - offset);
    }
    totalMag = totalMag / (SAMPLES/2);
    
    // Ultra-aggressive noise gate
    if (totalMag < 60) totalMag = 0;
    
    int waveHeight = (int)(totalMag * 0.3);
    if (waveHeight > centerY - 10) waveHeight = centerY - 10;
    if (waveHeight < 2) waveHeight = 2;
    
    if (waveHeight > linePeaks[0]) {
        linePeaks[0] = waveHeight;
    } else {
        linePeaks[0] -= 12;
        if (linePeaks[0] < 2) linePeaks[0] = 2;
    }
    
    int currentHeight = (int)linePeaks[0];
    
    // Draw sine wave that oscillates vertically
    for (int x = 0; x < dw - 1; x++) {
        float angle = (float)x / dw * 6.283185307179586 * 2; // 2 full waves across screen
        float waveOffset = sin(angle) * currentHeight;
        int y = centerY + (int)waveOffset;
        
        // Ensure we stay within bounds with margin
        if (y < 2) y = 2;
        if (y > dh - 2) y = dh - 2;
        
        uint32_t color;
        float t = (float)x / dw;
        if (t < 0.33) color = TFT_RED;
        else if (t < 0.66) color = TFT_YELLOW;
        else color = TFT_GREEN;
        
        sprite.drawPixel(x, y, color);
        // Draw a thicker line by adding pixels above/below
        if (y > 2) sprite.drawPixel(x, y-1, color);
        if (y < dh-2) sprite.drawPixel(x, y+1, color);
    }
}

void drawPulseViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int centerX = dw / 2;
    int centerY = dh / 2;
    
    sprite.fillScreen(TFT_BLACK);
    
    if (!M5Cardputer.Mic.isEnabled()) return;
    if (!M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) return;
    
    long sum = 0;
    for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
    int16_t offset = sum / SAMPLES;
    
    float totalMag = 0;
    for (int i = 0; i < SAMPLES / 2; i++) {
        totalMag += abs(raw_samples[i] - offset);
    }
    totalMag = totalMag / (SAMPLES / 2);
    
    // Ultra-aggressive noise gate
    if (totalMag < 60) totalMag = 0;
    
    int radius = (int)(totalMag * 0.6);
    if (radius > centerX - 20) radius = centerX - 20;
    if (radius < 5) radius = 5;
    
    if (radius > pulsePeak) {
        pulsePeak = radius;
    } else {
        pulsePeak -= 8;
        if (pulsePeak < 5) pulsePeak = 5;
    }
    
    radius = (int)pulsePeak;
    
    for (int r = radius; r > 0; r -= 4) {
        float t = (float)r / radius;
        uint32_t color;
        if (t > 0.7) color = TFT_RED;
        else if (t > 0.4) color = TFT_YELLOW;
        else color = TFT_MAGENTA;
        
        sprite.drawCircle(centerX, centerY, r, color);
    }
    
    sprite.fillCircle(centerX, centerY, 4, TFT_WHITE);
}

void drawBurstViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int centerX = dw / 2;
    int centerY = dh / 2;
    
    sprite.fillScreen(TFT_BLACK);
    
    if (!M5Cardputer.Mic.isEnabled()) return;
    if (!M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) return;
    
    long sum = 0;
    for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
    int16_t offset = sum / SAMPLES;
    
    float totalMag = 0;
    for (int i = 0; i < SAMPLES / 2; i++) {
        totalMag += abs(raw_samples[i] - offset);
    }
    totalMag = totalMag / (SAMPLES / 2);
    
    // Ultra-aggressive noise gate
    if (totalMag < 60) totalMag = 0;
    
    int burstRadius = (int)(totalMag * 0.4);
    int maxRadius = min(centerX, centerY) - 15;
    if (burstRadius > maxRadius) burstRadius = maxRadius;
    if (burstRadius < 5) burstRadius = 5;
    
    if (burstRadius > burstPeak) {
        burstPeak = burstRadius;
    } else {
        burstPeak -= 10;
        if (burstPeak < 5) burstPeak = 5;
    }
    
    int currentRadius = (int)burstPeak;
    
    int numParticles = 50;
    for (int i = 0; i < numParticles; i++) {
        particles[i].angle += particles[i].speed * 0.05;
        particles[i].dist += particles[i].speed * (currentRadius / 10.0);
        
        if (particles[i].dist > currentRadius || particles[i].dist < 5) {
            particles[i].dist = 5 + random(10);
            particles[i].angle = random(360) * 0.017453292519943;
            particles[i].speed = 1 + random(3);
        }
        
        int px = centerX + (int)(cos(particles[i].angle) * particles[i].dist);
        int py = centerY + (int)(sin(particles[i].angle) * particles[i].dist);
        
        if (px >= 0 && px < dw && py >= 0 && py < dh) {
            float t = particles[i].dist / currentRadius;
            uint32_t color;
            if (t < 0.33) color = TFT_RED;
            else if (t < 0.66) color = TFT_YELLOW;
            else color = TFT_GREEN;
            
            sprite.drawPixel(px, py, color);
            if (particles[i].dist > 15) {
                sprite.drawPixel(px+1, py, color);
                sprite.drawPixel(px, py+1, color);
            }
        }
    }
    
    for (int r = currentRadius; r > 0; r -= 8) {
        float t = (float)r / currentRadius;
        uint32_t color;
        if (t > 0.7) color = TFT_RED;
        else if (t > 0.4) color = TFT_YELLOW;
        else color = TFT_GREEN;
        sprite.drawCircle(centerX, centerY, r, color);
    }
    
    sprite.fillCircle(centerX, centerY, 3, TFT_WHITE);
}

void drawRadarViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int centerX = dw / 2;
    int centerY = dh / 2;
    int maxR = min(dw, dh) / 2 - 15;
    
    sprite.fillScreen(TFT_BLACK);
    
    // 1. Process Audio and Update Blips
    float currentMag = 0;
    int peakFreqIdx = 0;
    float peakFreqMag = 0;

    if (M5Cardputer.Mic.isEnabled() && M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) {
        long sum = 0;
        for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
        int16_t offset = sum / SAMPLES;
        
        for (int i = 0; i < SAMPLES; i++) {
            vReal[i] = (float)(raw_samples[i] - offset);
            vImag[i] = 0;
        }
        FFT.windowing(FFT_WIN_TYP_HAMMING, FFT_FORWARD);
        FFT.compute(FFT_FORWARD);
        FFT.complexToMagnitude();
        
        // Find peak frequency and overall intensity
        for (int i = 2; i < 60; i++) {
            currentMag += vReal[i];
            if (vReal[i] > peakFreqMag) {
                peakFreqMag = vReal[i];
                peakFreqIdx = i;
            }
        }
        currentMag /= 58.0;
        
        // Update Grid Pulse
        if (currentMag > radarGridPulse) radarGridPulse = currentMag;
        else radarGridPulse *= 0.92;

        // Store data at current angle
        int angleDeg = (int)(radarAngle * 57.2958) % 360;
        if (angleDeg < 0) angleDeg += 360;
        
        if (peakFreqMag > 150) {
            radarBlips[angleDeg] = peakFreqMag;
            // Map frequency index to radius (Low freq = inner, High freq = outer)
            radarFreqs[angleDeg] = map(peakFreqIdx, 2, 60, 10, maxR);
        }
    }
    
    // 2. Draw Radar Grid (Pulses with audio)
    uint8_t pulseAlpha = map((int)radarGridPulse, 0, 1000, 30, 150);
    if (pulseAlpha > 255) pulseAlpha = 255;
    uint16_t gridColor = blendColor(TFT_GREEN, TFT_BLACK, pulseAlpha);
    
    for (int i = 1; i <= 4; i++) {
        int r = maxR * i / 4;
        // Subtle expansion effect when pulsing
        if (radarGridPulse > 200) r += (int)(radarGridPulse * 0.005);
        sprite.drawCircle(centerX, centerY, r, gridColor);
    }
    sprite.drawLine(centerX - maxR, centerY, centerX + maxR, centerY, gridColor);
    sprite.drawLine(centerX, centerY - maxR, centerX, centerY + maxR, gridColor);
    
    // 3. Draw Blips with Fading Trail
    int currentDeg = (int)(radarAngle * 57.2958) % 360;
    for (int i = 0; i < 360; i++) {
        if (radarBlips[i] > 0) {
            float angle = i * 0.0174533;
            int diff = (currentDeg - i + 360) % 360;
            
            if (diff < 180) { // Only show blips "behind" the sweep
                float fade = 1.0 - (diff / 180.0);
                int dist = (int)radarFreqs[i];
                
                int bx = centerX + cos(angle) * dist;
                int by = centerY + sin(angle) * dist;
                
                // Color based on frequency (dist)
                uint16_t baseColor = TFT_GREEN;
                if (dist > maxR * 0.7) baseColor = TFT_RED;
                else if (dist > maxR * 0.4) baseColor = TFT_YELLOW;
                
                uint16_t blipColor = blendColor(baseColor, TFT_BLACK, (uint8_t)(fade * 255));
                int size = (radarBlips[i] > 800) ? 3 : 2;
                sprite.fillCircle(bx, by, size, blipColor);
                
                // Decay blips
                radarBlips[i] *= 0.97;
                if (radarBlips[i] < 10) radarBlips[i] = 0;
            }
        }
    }
    
    // 4. Draw Sweep Beam as a Waveform
    for (int i = 0; i < maxR; i++) {
        // Use raw audio to wiggle the sweep line
        int sampleIdx = map(i, 0, maxR, 0, SAMPLES - 1);
        float wiggle = (raw_samples[sampleIdx] / 32768.0) * (currentMag * 0.1);
        
        float beamAngle = radarAngle + wiggle;
        int sx = centerX + cos(beamAngle) * i;
        int sy = centerY + sin(beamAngle) * i;
        
        sprite.drawPixel(sx, sy, TFT_GREEN);
        
        // Add trailing edge
        if (i % 2 == 0) {
            float trailAngle = radarAngle - 0.05 + wiggle;
            int tx = centerX + cos(trailAngle) * i;
            int ty = centerY + sin(trailAngle) * i;
            sprite.drawPixel(tx, ty, 0x03E0); // Dark green
        }
    }
    
    radarAngle += 0.06;
    if (radarAngle > 6.283185) radarAngle = 0;
}

void drawWavesViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    // Shift centerY down slightly to account for the header and balance the bottom gap
    int centerY = (dh + 28) / 2; 
    
    sprite.fillScreen(TFT_BLACK);
    
    if (!M5Cardputer.Mic.isEnabled()) return;
    if (!M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) return;
    
    long sum = 0;
    for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
    int16_t offset = sum / SAMPLES;
    
    int numWaves = 6;
    uint32_t colors[6] = {TFT_RED, TFT_ORANGE, TFT_YELLOW, TFT_GREEN, TFT_CYAN, TFT_BLUE};
    
    for (int w = 0; w < numWaves; w++) {
        int startIdx = w * (SAMPLES / numWaves / 2);
        int endIdx = startIdx + (SAMPLES / numWaves / 2);
        
        float segmentMag = 0;
        for (int i = startIdx; i < endIdx; i++) {
            segmentMag += abs(raw_samples[i] - offset);
        }
        segmentMag /= (endIdx - startIdx);
        
        // Ultra-aggressive noise gate
        if (segmentMag < 60) segmentMag = 0;
        
        int waveHeight = (int)(segmentMag * 0.3);
        if (waveHeight > 40) waveHeight = 40;
        if (waveHeight < 2) waveHeight = 2;
        
        if (waveHeight > wavesPeaks[w]) {
            wavesPeaks[w] = waveHeight;
        } else {
            wavesPeaks[w] -= 12;
            if (wavesPeaks[w] < 2) wavesPeaks[w] = 2;
        }
        
        int currentHeight = (int)wavesPeaks[w];
        int yOffset = (w - 2) * 16;
        
        int prevX = 0;
        int prevY = centerY + yOffset + sin(0.0 + wavesOffsets[w]) * currentHeight;
        
        for (int x = 1; x < dw; x += 2) {
            float angle = (float)x / dw * 6.283185307179586 * 2;
            float waveOffset = sin(angle + wavesOffsets[w]) * currentHeight;
            int y = centerY + yOffset + (int)waveOffset;
            
            // Utilization of the full screen height while respecting the header
            if (y < 30) y = 30; // Protect header area
            if (y > dh - 2) y = dh - 2; // Use full bottom
            
            sprite.drawLine(prevX, prevY, x, y, colors[w]);
            prevX = x;
            prevY = y;
        }
        
        wavesOffsets[w] += 0.2 + w * 0.05;
    }
}

void drawRainViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    float totalMag = 0;
    
    if (M5Cardputer.Mic.isEnabled() && M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) {
        long sum = 0;
        for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
        int16_t offset = sum / SAMPLES;
        for (int i = 0; i < SAMPLES / 2; i++) totalMag += abs(raw_samples[i] - offset);
        totalMag = totalMag / (SAMPLES / 2);
    }
    
    sprite.fillScreen(TFT_BLACK);
    
    int targetDrops = (totalMag > 60) ? map((int)totalMag, 60, 2000, 10, MAX_DROPS) : 5;
    if (targetDrops > MAX_DROPS) targetDrops = MAX_DROPS;
    
    for (int i = 0; i < MAX_DROPS; i++) {
        if (i < targetDrops && !dropActive[i]) {
            dropActive[i] = true;
            dropX[i] = random(dw);
            dropY[i] = random(-20, 0);
            dropSpeed[i] = 2 + random(4) + totalMag * 0.01;
            dropLen[i] = 3 + random(4);
            dropBright[i] = 150 + random(106);
        }
        
        if (dropActive[i]) {
            dropY[i] += dropSpeed[i];
            if (dropY[i] > dh) {
                dropActive[i] = false;
                continue;
            }
            uint16_t color = sprite.color565(0, 100 + dropBright[i] / 4, 180 + dropBright[i] / 6);
            for (int l = 0; l < dropLen[i] && dropY[i] - l >= 0; l++) {
                sprite.drawPixel((int)dropX[i], (int)dropY[i] - l, color);
            }
        }
    }
}

void drawDriftViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int cx = dw / 2;
    float totalMag = 0;
    
    if (M5Cardputer.Mic.isEnabled() && M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) {
        long sum = 0;
        for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
        int16_t offset = sum / SAMPLES;
        for (int i = 0; i < SAMPLES / 2; i++) totalMag += abs(raw_samples[i] - offset);
        totalMag = totalMag / (SAMPLES / 2);
    }
    
    sprite.fillScreen(TFT_BLACK);
    
    int target = (totalMag > 60) ? map((int)totalMag, 60, 2000, 12, MAX_DRIFT) : 6;
    if (target > MAX_DRIFT) target = MAX_DRIFT;
    float speedScale = 0.5 + totalMag * 0.004;
    
    for (int i = 0; i < MAX_DRIFT; i++) {
        if (i < target && !driftActive[i]) {
            driftActive[i] = true;
            driftFromLeft[i] = random(2);
            driftX[i] = driftFromLeft[i] ? -10 : dw + 10;
            driftY[i] = 2 + random(dh - 4);
            driftSpeed[i] = 1.0 + random(20) * 0.1 + speedScale;
            driftBright[i] = 180 + random(76);
        }
        if (driftActive[i]) {
            if (driftFromLeft[i]) {
                driftX[i] += driftSpeed[i];
            } else {
                driftX[i] -= driftSpeed[i];
            }
            bool passed = driftFromLeft[i] ? (driftX[i] > dw + 10) : (driftX[i] < -10);
            if (passed) {
                driftActive[i] = false;
                continue;
            }
            float dist = abs(driftX[i] - cx) / (float)cx;
            uint8_t fade = driftBright[i] * (0.15 + dist * 0.85);
            if (driftFromLeft[i]) {
                uint16_t col = sprite.color565(fade, fade / 4, 0);
                sprite.fillCircle((int)driftX[i], (int)driftY[i], 2, col);
                sprite.drawPixel((int)driftX[i] - 1, (int)driftY[i], col);
                sprite.drawPixel((int)driftX[i] + 1, (int)driftY[i], col);
            } else {
                uint16_t col = sprite.color565(0, fade / 2, fade);
                sprite.fillCircle((int)driftX[i], (int)driftY[i], 2, col);
                sprite.drawPixel((int)driftX[i], (int)driftY[i] - 1, col);
                sprite.drawPixel((int)driftX[i], (int)driftY[i] + 1, col);
            }
        }
    }
}

void drawTronViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    float totalMag = 0;

    if (M5Cardputer.Mic.isEnabled() && M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) {
        long sum = 0;
        for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
        int16_t offset = sum / SAMPLES;
        for (int i = 0; i < SAMPLES / 2; i++) totalMag += abs(raw_samples[i] - offset);
        totalMag = totalMag / (SAMPLES / 2);
    }

    sprite.fillScreen(TFT_BLACK);

    int cols = 14, rows = 8;
    float cellW = (float)dw / (cols + 1);
    float cellH = (float)dh / (rows + 1);
    float wave = totalMag * 0.005;
    unsigned long t = millis();

    for (int r = 0; r < rows; r++) {
        int prevX = 0, prevY = 0;
        for (int c = 0; c < cols; c++) {
            float xOff = (c + 1) * cellW;
            float yOff = (r + 1) * cellH + sin(c * 0.6 + t * 0.005) * wave * 20;
            int sx = (int)xOff;
            int sy = (int)yOff;

            if (sx < 0 || sx >= dw || sy < 0 || sy >= dh) continue;

            uint8_t bright = 80 + (uint8_t)(totalMag * 0.1);
            if (bright > 220) bright = 220;
            uint16_t col = sprite.color565(0, bright / 2, bright);

            sprite.drawPixel(sx, sy, TFT_WHITE);
            if (c > 0) sprite.drawLine(prevX, prevY, sx, sy, col);
            if (r > 0) {
                float yOffPrev = r * cellH + sin(c * 0.6 + t * 0.005) * wave * 20;
                int topY = (int)yOffPrev;
                uint8_t b2 = bright * 2 / 3;
                sprite.drawLine(sx, topY, sx, sy, sprite.color565(0, b2 / 2, b2));
            }
            prevX = sx;
            prevY = sy;
        }
    }
}

void drawGalaxyViz() {
    int dw = sprite.width();
    int dh = sprite.height();
    int cx = dw / 2, cy = dh / 2;
    float totalMag = 0;

    if (M5Cardputer.Mic.isEnabled() && M5Cardputer.Mic.record(raw_samples, SAMPLES, SAMPLE_RATE)) {
        long sum = 0;
        for (int i = 0; i < SAMPLES; i++) sum += raw_samples[i];
        int16_t offset = sum / SAMPLES;
        for (int i = 0; i < SAMPLES / 2; i++) totalMag += abs(raw_samples[i] - offset);
        totalMag = totalMag / (SAMPLES / 2);
    }

    sprite.fillScreen(TFT_BLACK);

    float energy = (totalMag > 60) ? totalMag * 0.005 : 0.0;
    if (energy > 6.0) energy = 6.0;
    float speedMul = 0.2 + energy * 1.2;
    uint8_t ampBright = 30 + (uint8_t)(energy * 40);
    if (ampBright > 255) ampBright = 255;
    uint8_t flare = (energy > 2.0) ? (uint8_t)((energy - 2.0) * 60) : 0;
    if (flare > 120) flare = 120;

    for (int i = 0; i < GALAXY_STARS; i++) {
        starAngle[i] += starSpeed[i] * speedMul;
        if (starAngle[i] > 6.2832) starAngle[i] -= 6.2832;

        float twinkle = sin(starTwinkle[i] + millis() * 0.004) * 0.4 + 0.6;
        uint8_t bright = (uint8_t)(twinkle * ampBright) + flare;
        if (bright > 255) bright = 255;

        float r = starRadius[i];
        int sx = cx + (int)(cos(starAngle[i]) * r);
        int sy = cy + (int)(sin(starAngle[i]) * r);
        if (sx < 0 || sx >= dw || sy < 0 || sy >= dh) continue;

        uint16_t col;
        if (r < 12) {
            col = sprite.color565(bright, bright * 4 / 5, bright / 3);
        } else if (r < 25) {
            col = sprite.color565(bright, bright / 2, bright * 4 / 5);
        } else {
            col = sprite.color565(bright / 4, bright / 3, bright);
        }
        sprite.drawPixel(sx, sy, col);
        if (bright > 160) {
            sprite.drawPixel(sx + 1, sy, col);
            sprite.drawPixel(sx, sy + 1, col);
        }
        if (bright > 220) {
            sprite.drawPixel(sx - 1, sy, col);
            sprite.drawPixel(sx, sy - 1, col);
        }
    }

    if (energy > 1.5) {
        uint8_t glow = (uint8_t)((energy - 1.5) * 40);
        if (glow > 80) glow = 80;
        sprite.fillCircle(cx, cy, 3, sprite.color565(glow, glow / 2, glow));
    }
}

void drawVisualizer() {
    if (showGalaxy) {
        drawGalaxyViz();
    } else if (showTunnel) {
        drawTronViz();
    } else if (showDrift) {
        drawDriftViz();
    } else if (showRain) {
        drawRainViz();
    } else if (showBurst) {
        drawBurstViz();
    } else if (showWaves) {
        drawWavesViz();
    } else if (showRadar) {
        drawRadarViz();
    } else if (showLine) {
        drawLineViz();
    } else if (showPulse) {
        drawPulseViz();
    } else {
        drawBarsViz();
    }
    
    // Header - Title left, mode right
    int dw = sprite.width();
    sprite.setTextSize(2);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
    sprite.setTextColor(TFT_ORANGE, TFT_BLACK);
    sprite.drawString("VISUALIZER", 10, 15);
    
    sprite.setTextSize(1);
    sprite.setTextDatum(m5gfx::textdatum_t::middle_right);
    sprite.setTextColor(TFT_YELLOW, TFT_BLACK);
    
    String mode = "01. BARS";
    if (showPulse) mode = "02. PULSE";
    else if (showLine) mode = "03. LINE";
    else if (showRadar) mode = "04. RADAR";
    else if (showWaves) mode = "05. WAVES";
    else if (showRain) mode = "06. RAIN";
    else if (showBurst) mode = "07. BURST";
    else if (showDrift) mode = "08. DRIFT";
    else if (showTunnel) mode = "09. GRID";
    else if (showGalaxy) mode = "10. GALAXY";
    
    sprite.drawString(mode, dw - 10, 15);
    
    sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
    
    M5Cardputer.Display.startWrite();
    sprite.pushSprite(0, 0);
    M5Cardputer.Display.endWrite();
}

void drawRecordingVisualizer() {
    int dw = sprite.width();
    int dh = sprite.height();
    int centerY = dh / 2;
    int maxHeight = centerY - 10; // Leave some margin
    
    // Clear previous waveform
    for (int x = 0; x < dw; x++) {
        if (prevWaveform[x] != 0) {
            sprite.drawPixel(x, centerY + prevWaveform[x], TFT_BLACK);
            sprite.drawPixel(x, centerY - prevWaveform[x], TFT_BLACK);
        }
    }
    
    // Calculate and draw new waveform
    for (int x = 0; x < dw && x < RECORD_SAMPLES; x++) {
        // Adjust scaling for 8kHz and boosted volume
        int sample = recordBuffer[x] >> 5; // More sensitive scaling for visual
        
        // Noise gate for recording visualizer
        if (abs(sample) < 5) sample = 0;
        
        // Constrain to display bounds
        if (sample > maxHeight) sample = maxHeight;
        if (sample < -maxHeight) sample = -maxHeight;
        
        prevWaveform[x] = sample;
        
        // Draw waveform
        sprite.drawPixel(x, centerY + sample, TFT_GREEN);
        sprite.drawPixel(x, centerY - sample, TFT_GREEN);
        
        // Add slight thickness
        if (abs(sample) > 2) {
            sprite.drawPixel(x, centerY + sample + (sample > 0 ? -1 : 1), TFT_GREEN);
            sprite.drawPixel(x, centerY - sample + (sample > 0 ? 1 : -1), TFT_GREEN);
        }
    }
}

void setup() {
    auto cfg = M5.config();
    M5Cardputer.begin(cfg);
    
    M5Cardputer.Display.startWrite();
    M5Cardputer.Display.setRotation(1);
    M5Cardputer.Display.setBrightness(160);
    
    sprite.createSprite(M5Cardputer.Display.width(), M5Cardputer.Display.height());
    
    M5Cardputer.Speaker.end();
    configureMic();
    
    // Initialize recorder
    Serial.println("Initializing recorder...");
    Serial.print("Free heap before allocation: ");
    Serial.println(ESP.getFreeHeap());
    
    initSDCard();
    initMemRecordings(); // Initialize memory recordings
    
    if (sdCardPresent) {
        Serial.println("SD card detected, scanning for existing recordings...");
        scanRecordings();
    } else {
        Serial.println("No SD card detected - listen-only mode");
    }
    
    // Allocate buffer for 5 seconds at 16kHz
    size_t bufferSize = (RECORD_TIME_MS * RECORD_SAMPLERATE) / 1000;
    Serial.print("Allocating recording buffer for ");
    Serial.print(bufferSize);
    Serial.println(" samples...");
    Serial.print("Memory needed: ");
    Serial.print(bufferSize * sizeof(int16_t));
    Serial.println(" bytes");
    
    recordData = (int16_t*)malloc(bufferSize * sizeof(int16_t));
    if (recordData) {
        recordDataSize = bufferSize;
        recordDataIndex = 0;
        Serial.println("Recorder buffer allocated successfully");
        Serial.print("Free heap after allocation: ");
        Serial.println(ESP.getFreeHeap());
    } else {
        recordDataSize = 0;
        recordDataIndex = 0;
        Serial.println("Recorder buffer allocation failed!");
    }
    memset(prevWaveform, 0, sizeof(prevWaveform));
    
    appState = SPLASH;
    goToVisualizer = false;
    showLine = false;
    showPulse = false;
    showBurst = false;
    showRadar = false;
    showWaves = false;
    showRain = false;
    showDrift = false;
    showTunnel = false;
    showGalaxy = false;
    memset(peaks, 0, sizeof(peaks));
    memset(linePeaks, 0, sizeof(linePeaks));
    pulsePeak = 0;
    burstPeak = 0;
    memset(wavesPeaks, 0, sizeof(wavesPeaks));
    for (int i = 0; i < 50; i++) {
        particles[i].angle = random(360) * 0.017453292519943;
        particles[i].dist = 5 + random(20);
        particles[i].speed = 1 + random(3);
    }
    for (int i = 0; i < MAX_DROPS; i++) {
        dropActive[i] = false;
        dropX[i] = random(240);
        dropY[i] = random(-20, 140);
        dropSpeed[i] = 2 + random(6);
        dropLen[i] = 3 + random(4);
        dropBright[i] = 150 + random(106);
    }
    for (int i = 0; i < MAX_DRIFT; i++) {
        driftActive[i] = false;
    }
    for (int i = 0; i < TUNNEL_DEPTH; i++) {
        tunnelZ[i] = 0.3 + i * 0.22;
    }
    for (int i = 0; i < GALAXY_STARS; i++) {
        starAngle[i] = random(628) * 0.01;
        float rnd = random(100) * 0.01;
        starRadius[i] = 5 + rnd * rnd * 55;
        starSpeed[i] = 0.01 + (1.0 / (starRadius[i] + 5)) * 0.5;
        starTwinkle[i] = random(628) * 0.01;
    }
}

int keyToggleDelay = 0;
bool justEntered = false;
bool justEnteredMenu = false;

void loop() {
    M5Cardputer.update();
    
    if (keyToggleDelay > 0) keyToggleDelay--;
    
    switch (appState) {
        case SPLASH: {
            drawSplashScreen();
            if (goToVisualizer) {
                appState = MENU;
                menuSelection = 0;
                goToVisualizer = false;
                keyToggleDelay = 15;
                justEnteredMenu = true;
            }
            if (M5Cardputer.BtnA.wasPressed() || M5Cardputer.Keyboard.isPressed()) {
                goToVisualizer = true;
            }
            break;
        }
            
        case MENU:
            drawMenu();
            if (justEnteredMenu) {
                justEnteredMenu = false;
            } else if (keyToggleDelay == 0) {
                auto keys = M5Cardputer.Keyboard.keysState();
                bool enterPressed = keys.enter;
                bool wPressed = false, sPressed = false;
                for (auto c : keys.word) {
                    if (c == 'w' || c == 'W') wPressed = true;
                    if (c == 's' || c == 'S') sPressed = true;
                }
                
                if (wPressed) {
                    menuSelection--;
                    if (menuSelection < -1) menuSelection = 2;
                    keyToggleDelay = 10;
                } else if (sPressed) {
                    menuSelection++;
                    if (menuSelection > 2) menuSelection = -1;
                    keyToggleDelay = 10;
                } else if (enterPressed || M5Cardputer.BtnA.wasPressed()) {
                    if (menuSelection == -1) {
                        appState = ABOUT;
                        keyToggleDelay = 20;
                    } else if (menuSelection == 0) {
                        appState = VISUALIZER;
                        M5Cardputer.Mic.end();
                        configureMic(SAMPLE_RATE); // Use visualizer sample rate
                        showLine = false;
                        showPulse = false;
                        showBurst = false;
                        showRadar = false;
                        showWaves = false;
                        showRain = false;
                        showDrift = false;
                        showTunnel = false;
                        showGalaxy = false;
                        justEntered = true;
                        keyToggleDelay = 20;
                        memset(peaks, 0, sizeof(peaks));
                        memset(linePeaks, 0, sizeof(linePeaks));
                        pulsePeak = 0;
                        burstPeak = 0;
                        memset(wavesPeaks, 0, sizeof(wavesPeaks));
                    } else if (menuSelection == 1) {
                        appState = METRONOME;
                        keyToggleDelay = 20;
                    } else {
                        appState = RECORDER;
                        keyToggleDelay = 20;
                    }
                    keyToggleDelay = 15;
                }
            }
            delay(33);
            break;
            
        case VISUALIZER:
            drawVisualizer();
            
            if (justEntered) {
                justEntered = false;
            } else if (keyToggleDelay == 0) {
                auto keys = M5Cardputer.Keyboard.keysState();
                if (keys.del) {
                    appState = MENU;
                    menuSelection = 0;
                    keyToggleDelay = 15;
                } else if (M5Cardputer.Keyboard.isPressed()) {
                    bool sPrev = false;
                    for (auto c : keys.word) {
                        if (c == 's' || c == 'S') { sPrev = true; break; }
                    }
                    
                    if (sPrev) {
                        if (!showPulse && !showLine && !showRadar && !showWaves && !showRain && !showBurst && !showDrift && !showTunnel && !showGalaxy) {
                            showGalaxy = true;
                        } else if (showGalaxy) { showGalaxy = false; showTunnel = true; }
                        else if (showTunnel) { showTunnel = false; showDrift = true; }
                        else if (showDrift) { showDrift = false; showBurst = true; }
                        else if (showBurst) { showBurst = false; showRain = true; }
                        else if (showRain) { showRain = false; showWaves = true; }
                        else if (showWaves) { showWaves = false; showRadar = true; }
                        else if (showRadar) { showRadar = false; showLine = true; }
                        else if (showLine) { showLine = false; showPulse = true; }
                        else if (showPulse) { showPulse = false; }
                    } else {
                        if (showGalaxy) { showGalaxy = false; }
                        else if (showTunnel) { showTunnel = false; showGalaxy = true; }
                        else if (showDrift) { showDrift = false; showTunnel = true; }
                        else if (showBurst) { showBurst = false; showDrift = true; }
                        else if (showRain) { showRain = false; showBurst = true; }
                        else if (showWaves) { showWaves = false; showRain = true; }
                        else if (showRadar) { showRadar = false; showWaves = true; }
                        else if (showLine) { showLine = false; showRadar = true; }
                        else if (showPulse) { showPulse = false; showLine = true; }
                        else { showPulse = true; }
                    }
                    keyToggleDelay = 15;
                    memset(peaks, 0, sizeof(peaks));
                    memset(linePeaks, 0, sizeof(linePeaks));
                    pulsePeak = 0;
                    burstPeak = 0;
                    memset(wavesPeaks, 0, sizeof(wavesPeaks));
                } else if (M5Cardputer.BtnA.wasPressed()) {
                    if (showGalaxy) { showGalaxy = false; }
                    else if (showTunnel) { showTunnel = false; showGalaxy = true; }
                    else if (showDrift) { showDrift = false; showTunnel = true; }
                    else if (showBurst) { showBurst = false; showDrift = true; }
                    else if (showRain) { showRain = false; showBurst = true; }
                    else if (showWaves) { showWaves = false; showRain = true; }
                    else if (showRadar) { showRadar = false; showWaves = true; }
                    else if (showLine) { showLine = false; showRadar = true; }
                    else if (showPulse) { showPulse = false; showLine = true; }
                    else { showPulse = true; }
                    keyToggleDelay = 15;
                    memset(peaks, 0, sizeof(peaks));
                    memset(linePeaks, 0, sizeof(linePeaks));
                    pulsePeak = 0;
                    burstPeak = 0;
                    memset(wavesPeaks, 0, sizeof(wavesPeaks));
                }
            }
            delay(33);
            break;
            
        case METRONOME:
            {
                if (!wasInMetronome) {
                    wasInMetronome = true;
                    M5Cardputer.Mic.end();
                    M5Cardputer.Speaker.begin();
                }
                auto keys = M5Cardputer.Keyboard.keysState();
                bool wPressed = false, sPressed = false, aPressed = false, dPressed = false, enterPressed = keys.enter;
                for (auto c : keys.word) {
                    if (c == 'w' || c == 'W') wPressed = true;
                    if (c == 's' || c == 'S') sPressed = true;
                    if (c == 'a' || c == 'A') aPressed = true;
                    if (c == 'd' || c == 'D') dPressed = true;
                }
                
                if (keyToggleDelay == 0) {
                    if (wPressed) {
                        bpm += 10;
                        if (bpm > 320) bpm = 320;
                        oscBaseTime = millis();
                        keyToggleDelay = 8;
                    } else if (sPressed) {
                        bpm -= 10;
                        if (bpm < 60) bpm = 60;
                        oscBaseTime = millis();
                        keyToggleDelay = 8;
                    } else if (aPressed) {
                        metronomeRunning = false;
                        timeSigIdx = (timeSigIdx - 1 + timeSigCount) % timeSigCount;
                        timeSig = timeSigBeats[timeSigIdx];
                        beatCount = 0;
                        keyToggleDelay = 15;
                    } else if (dPressed) {
                        metronomeRunning = false;
                        timeSigIdx = (timeSigIdx + 1) % timeSigCount;
                        timeSig = timeSigBeats[timeSigIdx];
                        beatCount = 0;
                        keyToggleDelay = 15;
                    } else if (enterPressed) {
                        metronomeRunning = !metronomeRunning;
                        if (metronomeRunning) {
                            lastBeatTime = millis();
                            beatCount = 0;
                            oscBaseTime = millis();
                        }
                        keyToggleDelay = 15;
                    } else if (keys.del) {
                        metronomeRunning = false;
                        wasInMetronome = false;
                        M5Cardputer.Speaker.end();
                        appState = MENU;
                        menuSelection = 0;
                        keyToggleDelay = 15;
                    }
                }
                
                sprite.fillScreen(TFT_BLACK);
                
                int dw = sprite.width();
                int dh = sprite.height();
                int cx = dw / 2;
                int cy = dh / 2 + 15; // Shifted down to make room for header
                int pendulumLen = 40;
                
                // Header - Title left, status right
                sprite.setTextSize(2);
                sprite.setTextDatum(m5gfx::textdatum_t::middle_left);
                sprite.setTextColor(TFT_ORANGE, TFT_BLACK);
                sprite.drawString("METRONOME", 10, 15);
                
                sprite.setTextSize(1);
                sprite.setTextDatum(m5gfx::textdatum_t::middle_right);
                if (metronomeRunning) {
                    sprite.setTextColor(TFT_GREEN, TFT_BLACK);
                    sprite.drawString("RUNNING", dw - 10, 15);
                } else {
                    sprite.setTextColor(TFT_YELLOW, TFT_BLACK);
                    sprite.drawString(timeSigLabels[timeSigIdx], dw - 10, 15);
                }
                
                // Reset datum for other elements
                sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
                
                sprite.drawCircle(cx, cy, 5, TFT_WHITE);
                
                if (metronomeRunning) {
                    unsigned long beatInterval = 60000 / bpm;
                    unsigned long currentTime = millis();
                    if (currentTime - lastBeatTime >= beatInterval) {
                        if (lastBeatTime == 0) lastBeatTime = currentTime;
                        else lastBeatTime += beatInterval;
                        if (currentTime - lastBeatTime > beatInterval) lastBeatTime = currentTime;

                        int freq = (beatCount == 0) ? 2000 : 1000;
                        M5Cardputer.Speaker.setVolume(180);
                        M5Cardputer.Speaker.tone(freq, 30);
                        M5Cardputer.Speaker.setVolume(255);
                        beatCount = (beatCount + 1) % timeSig;
                        oscBaseTime = currentTime;
                    }
                    unsigned long elapsed = currentTime - oscBaseTime;
                    if (elapsed == 0) elapsed = 1;
                    float phase = (float)elapsed / (float)beatInterval * 6.2831853f;
                    int swingPos = (int)(sin(phase) * pendulumLen);

                    uint16_t bobColor = (beatCount == 1) ? TFT_RED : TFT_GREEN;
                    sprite.drawLine(cx, cy, cx + swingPos, cy - pendulumLen, TFT_WHITE);
                    sprite.fillCircle(cx + swingPos, cy - pendulumLen, 6, bobColor);
                    
                    int beatY = 92;
                    int lit = beatCount;
                    if (lit == 0) lit = timeSig;
                    int startX = cx - (timeSig * 8) + 4;
                    for (int i = 0; i < timeSig; i++) {
                        int bx = startX + i * 16;
                        if (i < lit) {
                            uint16_t c = (lit == 1) ? TFT_RED : TFT_GREEN;
                            sprite.fillCircle(bx, beatY, 4, c);
                        } else {
                            sprite.drawCircle(bx, beatY, 4, TFT_DARKGREY);
                        }
                    }
                } else {
                    sprite.drawLine(cx, cy, cx, cy - pendulumLen, TFT_DARKGREY);
                    sprite.fillCircle(cx, cy - pendulumLen, 6, TFT_DARKGREY);
                    
                    int startX = cx - (timeSig * 8) + 4;
                    for (int i = 0; i < timeSig; i++) {
                        int bx = startX + i * 16;
                        sprite.drawCircle(bx, 92, 4, TFT_DARKGREY);
                    }
                }
                
                sprite.setTextSize(2);
                sprite.setTextDatum(m5gfx::textdatum_t::middle_center);
                sprite.setTextColor(TFT_WHITE, TFT_BLACK);
                char bpmStr[20];
                sprintf(bpmStr, "BPM: %d", bpm);
                sprite.drawString(bpmStr, cx, 108);
                
                sprite.setTextSize(1);
                sprite.setTextColor(TFT_GREEN, TFT_BLACK);
                if (metronomeRunning) {
                    sprite.drawString("WS:BPM | ENT:STOP | DEL:EXIT", cx, dh - 8);
                } else {
                    sprite.drawString("WS:BPM | AD:TIME | ENT:START | DEL:EXIT", cx, dh - 8);
                }
                
                M5Cardputer.Display.startWrite();
                sprite.pushSprite(0, 0);
                M5Cardputer.Display.endWrite();
            }
            if (!isRecording && !isPlaying) {
                delay(20);  // Only delay when idle to prevent gaps in audio
            }
            break;
            
        case RECORDER:
            drawEnhancedRecorderInterface();
            
            if (!wasInRecorder) {
                wasInRecorder = true;
                Serial.println("Entered recorder screen");
                
                isRecording = false;
                isPlaying = false;
                sdLoadFailed = false;
                
                if (sdCardPresent && playbackData) free(playbackData);
                playbackData = nullptr;
                playbackDataSize = 0;
                playbackPosition = 0;
                loadedRecordingIdx = -1;
                
                M5Cardputer.Mic.end();
                configureMic();
                
                if (sdCardPresent) {
                    scanRecordings();
                    if (currentRecording >= totalRecordings) {
                        currentRecording = totalRecordings > 0 ? totalRecordings - 1 : 0;
                    }
                    if (totalRecordings > 0) {
                        loadRecordingFromSD(currentRecording);
                        loadedRecordingIdx = currentRecording;
                    }
                } else if (totalMemRecordings > 0) {
                    if (currentMemRecording >= totalMemRecordings) {
                        currentMemRecording = totalMemRecordings - 1;
                    }
                    loadFromMemRecording(currentMemRecording);
                    loadedRecordingIdx = currentMemRecording;
                }
            }
            
            // Handle recording
            if (isRecording && recordData && recordDataSize > 0) {
                if (M5Cardputer.Mic.record(recordBuffer, RECORD_SAMPLES, RECORD_SAMPLERATE)) {
                    if (discardFirstBuffer) {
                        discardFirstBuffer = false;
                        // Skip the first stale buffer to reduce initial gap
                        return; 
                    }
                    
                    // Store recording data with buffer overflow protection
                    int samplesToStore = RECORD_SAMPLES;
                    if (recordDataIndex + samplesToStore > recordDataSize) {
                        samplesToStore = recordDataSize - recordDataIndex;
                    }
                    for (int i = 0; i < samplesToStore; i++) {
                        // Software gain: boost volume by 8x and constrain
                        int32_t boosted = recordBuffer[i] * 8;
                        if (boosted > 32767) boosted = 32767;
                        if (boosted < -32768) boosted = -32768;
                        recordData[recordDataIndex++] = (int16_t)boosted;
                    }
                    
                    // If buffer is full, stop recording
                    if (recordDataIndex >= recordDataSize) {
                        Serial.print("Buffer full, stopping recording (");
                        Serial.print(recordDataIndex);
                        Serial.println(" samples)");
                        isRecording = false;
                        
                        if (recordDataIndex > 0) {
                            bool success = false;
                            if (sdCardPresent) {
                                success = saveRecordingToSD();
                            } else {
                                success = saveToMemRecording();
                            }
                            freeRecordBuffer();
                            
                            if (success) {
                                showRecordingComplete = true;
                                recordingCompleteTime = millis();
                                if (sdCardPresent && totalRecordings > 0) {
                                    currentRecording = totalRecordings - 1;
                                    loadRecordingFromSD(currentRecording);
                                    loadedRecordingIdx = currentRecording;
                                } else if (!sdCardPresent && totalMemRecordings > 0) {
                                    currentMemRecording = totalMemRecordings - 1;
                                    loadFromMemRecording(currentMemRecording);
                                    loadedRecordingIdx = currentMemRecording;
                                }
                            }
                        }
                    }
                }
                
                if (isRecording && millis() - recordStartTime >= RECORD_TIME_MS) {
                    Serial.println("Time limit reached, stopping recording");
                    isRecording = false;
                    
                    if (recordDataIndex > 0) {
                        bool success = false;
                        if (sdCardPresent) {
                            success = saveRecordingToSD();
                        } else {
                            success = saveToMemRecording();
                        }
                        freeRecordBuffer();
                        
                        if (success) {
                            showRecordingComplete = true;
                            recordingCompleteTime = millis();
                            if (sdCardPresent && totalRecordings > 0) {
                                currentRecording = totalRecordings - 1;
                                loadRecordingFromSD(currentRecording);
                                loadedRecordingIdx = currentRecording;
                            } else if (!sdCardPresent && totalMemRecordings > 0) {
                                currentMemRecording = totalMemRecordings - 1;
                                loadFromMemRecording(currentMemRecording);
                                loadedRecordingIdx = currentMemRecording;
                            }
                        }
                    }
                }
            }
            
            // Handle playback
            if (isPlaying && playbackData && playbackDataSize > 0) {
                if (M5Cardputer.Speaker.isEnabled()) {
                    if (playbackPosition == 0) {
                        // Start playing the whole buffer at once
                        M5Cardputer.Speaker.playRaw(playbackData, playbackDataSize, RECORD_SAMPLERATE, false);
                        playbackPosition = 1; // Mark as started
                        playbackStartTime = millis();
                    } else {
                        // Update playback position for UI progress bar
                        unsigned long elapsed = millis() - playbackStartTime;
                        playbackPosition = (elapsed * RECORD_SAMPLERATE) / 1000;
                        if (playbackPosition > playbackDataSize) playbackPosition = playbackDataSize;
                    }
                    
                    if (!M5Cardputer.Speaker.isPlaying()) {
                        isPlaying = false;
                        playbackPosition = 0;
                        M5Cardputer.Speaker.end();
                        configureMic();
                    }
                } else {
                    isPlaying = false;
                    M5Cardputer.Speaker.end();
                    configureMic();
                }
            }
            
            // Handle keyboard input
            if (keyToggleDelay == 0) {
                auto keys = M5Cardputer.Keyboard.keysState();
                bool enterPressed = keys.enter;
                bool wPressed = false, sPressed = false, rPressed = false;
                bool bkspPressed = false;
                for (auto c : keys.word) {
                    if (c == 'w' || c == 'W') wPressed = true;
                    if (c == 's' || c == 'S') sPressed = true;
                    if (c == 'r' || c == 'R') rPressed = true;
                    if (c == '\b') bkspPressed = true; // Backspace key
                }
                
                if (keys.del || bkspPressed) {
                    // Handle delete/backspace functionality
                    if (isRecording) {
                        isRecording = false;
                        M5Cardputer.Mic.end();
                        configureMic();
                        recordDataIndex = 0;
                        Serial.println("Recording cancelled");
                        keyToggleDelay = 15;
                    } else if (isPlaying) {
                        isPlaying = false;
                        M5Cardputer.Speaker.end();
                        configureMic();
                        
                        if (sdCardPresent && totalRecordings > 0) {
                            unsigned long delStart = millis();
                            bool deleted = false;
                            // Retry with timeout
                            while (millis() - delStart < SD_TIMEOUT_MS) {
                                if (SD.remove(recordingFiles[currentRecording].c_str())) {
                                    deleted = true;
                                    break;
                                }
                                delay(1);
                            }
                            if (deleted) {
                                if (playbackData) {
                                    free(playbackData);
                                    playbackData = nullptr;
                                    playbackDataSize = 0;
                                    loadedRecordingIdx = -1;
                                }
                                scanRecordings();
                                if (totalRecordings > 0) {
                                    if (currentRecording >= totalRecordings) {
                                        currentRecording = totalRecordings - 1;
                                    }
                                    loadRecordingFromSD(currentRecording);
                                    loadedRecordingIdx = currentRecording;
                                }
                                showAudioDeleted = true;
                                audioDeletedTime = millis();
                            } else {
                                Serial.println("SD delete failed - disabling SD");
                                sdCardPresent = false;
                            }
                        } else if (!sdCardPresent && totalMemRecordings > 0) {
                            playbackData = nullptr;
                            playbackDataSize = 0;
                            loadedRecordingIdx = -1;
                            deleteMemRecording(currentMemRecording);
                            if (totalMemRecordings > 0) {
                                if (currentMemRecording >= totalMemRecordings) {
                                    currentMemRecording = totalMemRecordings - 1;
                                }
                                loadFromMemRecording(currentMemRecording);
                                loadedRecordingIdx = currentMemRecording;
                            }
                            showAudioDeleted = true;
                            audioDeletedTime = millis();
                        }
                        keyToggleDelay = 15;
                    } else {
                        appState = MENU;
                        menuSelection = 0;
                        wasInRecorder = false;
                        configureMic();
                        keyToggleDelay = 15;
                    }
                } else if (enterPressed) {
                    if (isRecording) {
                        isRecording = false;
                        if (recordDataIndex > 0) {
                            bool success = false;
                            if (sdCardPresent) {
                                success = saveRecordingToSD();
                            } else {
                                success = saveToMemRecording();
                            }
                            freeRecordBuffer();
                            
                            if (success) {
                                showRecordingComplete = true;
                                recordingCompleteTime = millis();
                                if (sdCardPresent && totalRecordings > 0) {
                                    currentRecording = totalRecordings - 1;
                                    loadRecordingFromSD(currentRecording);
                                    loadedRecordingIdx = currentRecording;
                                } else if (!sdCardPresent && totalMemRecordings > 0) {
                                    currentMemRecording = totalMemRecordings - 1;
                                    loadFromMemRecording(currentMemRecording);
                                    loadedRecordingIdx = currentMemRecording;
                                }
                            }
                        }
                        keyToggleDelay = 15;
                    } else if (isPlaying) {
                        isPlaying = false;
                        M5Cardputer.Speaker.end();
                        configureMic();
                        keyToggleDelay = 15;
                    } else if (sdCardPresent && totalRecordings > 0) {
                        loadRecordingFromSD(currentRecording);
                        loadedRecordingIdx = currentRecording;
                        if (playbackData && playbackDataSize > 0) {
                            isPlaying = true;
                            playbackPosition = 0;
                            M5Cardputer.Mic.end();
                            M5Cardputer.Speaker.begin();
                            keyToggleDelay = 15;
                        }
                    } else if (!sdCardPresent && totalMemRecordings > 0) {
                        loadFromMemRecording(currentMemRecording);
                        loadedRecordingIdx = currentMemRecording;
                        if (playbackData && playbackDataSize > 0) {
                            isPlaying = true;
                            playbackPosition = 0;
                            M5Cardputer.Mic.end();
                            M5Cardputer.Speaker.begin();
                            keyToggleDelay = 15;
                        }
                    } else if (!isRecording && !isPlaying && M5Cardputer.Mic.isEnabled()) {
                        if (ensureRecordBuffer()) {
                            if (sdCardPresent && playbackData) free(playbackData);
                            playbackData = nullptr;
                            playbackDataSize = 0;
                            loadedRecordingIdx = -1;
                            isRecording = true;
                            discardFirstBuffer = true;
                            recordStartTime = millis();
                            recordDataIndex = 0;
                            memset(prevWaveform, 0, sizeof(prevWaveform));
                            keyToggleDelay = 15;
                        } else if (!sdCardPresent && totalMemRecordings >= MAX_MEM_RECORDINGS) {
                            showMemFull = true;
                            memFullTime = millis();
                        }
                    }
                } else if (!isRecording && !isPlaying) {
                    if (rPressed && M5Cardputer.Mic.isEnabled()) {
                        if (ensureRecordBuffer()) {
                            if (sdCardPresent && playbackData) free(playbackData);
                            playbackData = nullptr;
                            playbackDataSize = 0;
                            loadedRecordingIdx = -1;
                            isRecording = true;
                            discardFirstBuffer = true;
                            recordStartTime = millis();
                            recordDataIndex = 0;
                            memset(prevWaveform, 0, sizeof(prevWaveform));
                            keyToggleDelay = 15;
                        } else if (!sdCardPresent && totalMemRecordings >= MAX_MEM_RECORDINGS) {
                            showMemFull = true;
                            memFullTime = millis();
                        }
                    } else if (sdCardPresent && totalRecordings > 0) {
                        if (wPressed) {
                            currentRecording++;
                            if (currentRecording >= totalRecordings) currentRecording = 0;
                            sdLoadFailed = false;
                            if (currentRecording != loadedRecordingIdx) {
                                loadRecordingFromSD(currentRecording);
                                loadedRecordingIdx = currentRecording;
                            }
                            keyToggleDelay = 10;
                        } else if (sPressed) {
                            currentRecording--;
                            if (currentRecording < 0) currentRecording = totalRecordings - 1;
                            sdLoadFailed = false;
                            if (currentRecording != loadedRecordingIdx) {
                                loadRecordingFromSD(currentRecording);
                                loadedRecordingIdx = currentRecording;
                            }
                            keyToggleDelay = 10;
                        }
                    } else if (!sdCardPresent && totalMemRecordings > 0) {
                        if (wPressed) {
                            currentMemRecording++;
                            if (currentMemRecording >= totalMemRecordings) currentMemRecording = 0;
                            if (currentMemRecording != loadedRecordingIdx) {
                                loadFromMemRecording(currentMemRecording);
                                loadedRecordingIdx = currentMemRecording;
                            }
                            keyToggleDelay = 10;
                        } else if (sPressed) {
                            currentMemRecording--;
                            if (currentMemRecording < 0) currentMemRecording = totalMemRecordings - 1;
                            if (currentMemRecording != loadedRecordingIdx) {
                                loadFromMemRecording(currentMemRecording);
                                loadedRecordingIdx = currentMemRecording;
                            }
                            keyToggleDelay = 10;
                        }
                    }
                }
            }
            delay(10);
            break;
            
        case ABOUT:
            drawAboutScreen();
            if (keyToggleDelay == 0) {
                auto keys = M5Cardputer.Keyboard.keysState();
                if (keys.del || keys.enter || M5Cardputer.BtnA.wasPressed()) {
                    appState = MENU;
                    menuSelection = -1; // Keep it on the about link
                    keyToggleDelay = 15;
                }
            }
            delay(33);
            break;
    }
}
