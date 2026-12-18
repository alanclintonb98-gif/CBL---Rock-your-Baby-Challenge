
#include <libpynq.h>
#include <stdio.h>
#include <stdint.h>
#include <signal.h>
#include <time.h>
#include <pthread.h>
#include <string.h>

#define SAMPLE_INTERVAL 10
#define SAMPLE_COUNT 150
#define GRAPH_REFRESH 100
#define BPM_REFRESH 1000
#define SIGNAL_TIMEOUT 2000

#define GRAPH_LEFT  40
#define GRAPH_RIGHT 228
#define GRAPH_HIGH  122
#define GRAPH_LOW   190

#define BACKGROUND 0x10C4
#define GRID_COLOR 0x3186
#define TEXT_GRAY  0xBDF7
#define WAVE_COLOR 0x07E0

display_t display;

FontxFile smallFont[2];
FontxFile largeFont[2];

volatile sig_atomic_t running = 1;

pthread_mutex_t dataLock = PTHREAD_MUTEX_INITIALIZER;

// Heartbeat data
int samples[SAMPLE_COUNT] = {0};
int sampleIndex = 0;

int currentBPM = 0;
int signalDetected = 0;

char trend[16] = "WAITING";

// Stop the program using Ctrl+C
void stop_program(int sig)
{
    (void)sig;
    running = 0;
}

// Current time in milliseconds
long long millis(void)
{
    struct timespec time;

    clock_gettime(CLOCK_MONOTONIC, &time);

    return (long long)time.tv_sec * 1000
         + time.tv_nsec / 1000000;
}

// Draw a line with 180-degree rotation
void drawLine(int x1, int y1,
              int x2, int y2,
              uint16_t color)
{
    displayDrawLine(
        &display,
        239 - x1,
        239 - y1,
        239 - x2,
        239 - y2,
        color
    );
}

// Draw a filled rectangle
void fillRect(int x1, int y1,
              int x2, int y2,
              uint16_t color)
{
    displayDrawFillRect(
        &display,
        239 - x2,
        239 - y2,
        239 - x1,
        239 - y1,
        color
    );
}

// Draw small text
void drawText(int x, int y,
              const char *text,
              uint16_t color)
{
    displayDrawString(
        &display,
        smallFont,
        239 - x,
        239 - y,
        (uint8_t *)text,
        color
    );
}

// Draw large text
void drawLargeText(int x, int y,
                   const char *text,
                   uint16_t color)
{
    displayDrawString(
        &display,
        largeFont,
        239 - x,
        239 - y,
        (uint8_t *)text,
        color
    );
}

// Draw the stationary interface
void drawInterface(void)
{
    displayFillScreen(&display, BACKGROUND);

    drawText(48, 23,
             "HEARTBEAT MONITOR", RGB_WHITE);

    drawLine(10, 30, 230, 30, GRID_COLOR);

    drawText(12, 49, "HEART RATE", TEXT_GRAY);
    drawText(152, 49, "TREND", TEXT_GRAY);

    drawText(76, 83, "BPM", TEXT_GRAY);

    // Graph voltage labels
    drawText(3, 128, "3.3V", TEXT_GRAY);
    drawText(11, 194, "0V", TEXT_GRAY);

    // Graph time labels
    drawText(36, 209, "0s", TEXT_GRAY);
    drawText(87, 209, "0.5s", TEXT_GRAY);
    drawText(149, 209, "1.0s", TEXT_GRAY);
    drawText(198, 209, "1.5s", TEXT_GRAY);

    drawLine(10, 214, 230, 214, GRID_COLOR);

    drawText(10, 221,
             "Sampling: 100 Hz", TEXT_GRAY);

    drawText(198, 221, "AR4", WAVE_COLOR);
}

// Draw the graph grid
void drawGrid(void)
{
    for (int i = 0; i <= 4; i++)
    {
        int y = GRAPH_HIGH +
            i * (GRAPH_LOW - GRAPH_HIGH) / 4;

        drawLine(GRAPH_LEFT, y,
                 GRAPH_RIGHT, y,
                 GRID_COLOR);
    }

    for (int i = 0; i <= 6; i++)
    {
        int x = GRAPH_LEFT +
            i * (GRAPH_RIGHT - GRAPH_LEFT) / 6;

        drawLine(x, GRAPH_HIGH,
                 x, GRAPH_LOW,
                 GRID_COLOR);
    }
}

// Read the real heartbeat signal
void *sampleHeartbeat(void *arg)
{
    (void)arg;

    int previousState = gpio_get_level(IO_AR4);

    long long lastBeat = 0;
    long long lastUpdate = millis();

    int previousBPM = 0;

    // Store recent heartbeat intervals
    long long intervals[32];
    long long beatTimes[32];

    int intervalIndex = 0;
    int intervalCount = 0;

    struct timespec nextSample;

    clock_gettime(CLOCK_MONOTONIC, &nextSample);

    while (running)
    {
        long long now = millis();

        int state = gpio_get_level(IO_AR4);

        pthread_mutex_lock(&dataLock);

        // Store the actual GPIO sample
        samples[sampleIndex] = state;

        sampleIndex++;

        if (sampleIndex >= SAMPLE_COUNT)
        {
            sampleIndex = 0;
        }

        // Detect a rising edge
        if (state == 1 && previousState == 0)
        {
            if (lastBeat == 0)
            {
                lastBeat = now;
            }
            else
            {
                long long interval = now - lastBeat;

                // Reject very short false pulses
                if (interval >= 200)
                {
                    if (interval <= 1500)
                    {
                        intervals[intervalIndex] = interval;
                        beatTimes[intervalIndex] = now;

                        intervalIndex =
                            (intervalIndex + 1) % 32;

                        if (intervalCount < 32)
                        {
                            intervalCount++;
                        }

                        signalDetected = 1;
                    }
                    else
                    {
                        intervalCount = 0;
                        intervalIndex = 0;
                        signalDetected = 0;
                        currentBPM = 0;
                        previousBPM = 0;
                    }

                    lastBeat = now;
                }
            }
        }

        previousState = state;

        // Detect loss of heartbeat signal
        if (lastBeat != 0 &&
            now - lastBeat > SIGNAL_TIMEOUT)
        {
            signalDetected = 0;
            currentBPM = 0;
            previousBPM = 0;

            intervalCount = 0;
            intervalIndex = 0;
            lastBeat = 0;

            strcpy(trend, "WAITING");
        }

        // Update BPM once per second
        if (now - lastUpdate >= BPM_REFRESH)
        {
            lastUpdate = now;

            if (signalDetected)
            {
                long long total = 0;
                int count = 0;

                // Use intervals from the last 5 seconds
                for (int i = 0; i < intervalCount; i++)
                {
                    if (now - beatTimes[i] <= 5000)
                    {
                        total += intervals[i];
                        count++;
                    }
                }

                if (count > 0 && total > 0)
                {
                    int newBPM =
                        (int)((60000.0 * count / total)
                        + 0.5);

                    // Determine heartbeat trend
                    if (previousBPM == 0)
                    {
                        strcpy(trend, "STABLE");
                    }
                    else if (newBPM > previousBPM + 3)
                    {
                        strcpy(trend, "RISING");
                    }
                    else if (newBPM < previousBPM - 3)
                    {
                        strcpy(trend, "FALLING");
                    }
                    else
                    {
                        strcpy(trend, "STABLE");
                    }

                    currentBPM = newBPM;
                    previousBPM = newBPM;
                }
            }
        }

        pthread_mutex_unlock(&dataLock);

        // Schedule the next sample after 10 ms
        nextSample.tv_nsec +=
            SAMPLE_INTERVAL * 1000000L;

        if (nextSample.tv_nsec >= 1000000000L)
        {
            nextSample.tv_sec++;
            nextSample.tv_nsec -= 1000000000L;
        }

        clock_nanosleep(
            CLOCK_MONOTONIC,
            TIMER_ABSTIME,
            &nextSample,
            NULL
        );
    }

    return NULL;
}

// Update BPM and trend on the LCD
void updateMeasurements(void)
{
    int bpm;
    int detected;
    char currentTrend[16];
    char bpmText[8];

    pthread_mutex_lock(&dataLock);

    bpm = currentBPM;
    detected = signalDetected;

    strcpy(currentTrend, trend);

    pthread_mutex_unlock(&dataLock);

    // Clear previous BPM, trend and status
    fillRect(10, 51, 74, 88, BACKGROUND);
    fillRect(140, 51, 233, 88, BACKGROUND);
    fillRect(10, 89, 233, 118, BACKGROUND);

    if (bpm > 0)
    {
        snprintf(bpmText, sizeof(bpmText),
                 "%d", bpm);

        drawLargeText(12, 84,
                      bpmText, RGB_WHITE);
    }
    else
    {
        drawLargeText(12, 84,
                      "---", RGB_WHITE);
    }

    uint16_t trendColor = WAVE_COLOR;

    if (strcmp(currentTrend, "RISING") == 0)
    {
        trendColor = RGB_YELLOW;
    }
    else if (strcmp(currentTrend, "FALLING") == 0)
    {
        trendColor = RGB_CYAN;
    }

    drawText(148, 77,
             currentTrend, trendColor);

    if (detected)
    {
        drawText(12, 105,
                 "SIGNAL DETECTED", WAVE_COLOR);
    }
    else
    {
        drawText(12, 105,
                 "WAITING FOR SIGNAL", RGB_YELLOW);
    }

    if (bpm > 0)
    {
        printf("BPM: %d | Trend: %s\n",
               bpm, currentTrend);
    }
    else
    {
        printf("Waiting for heartbeat...\n");
    }

    fflush(stdout);
}

// Draw the actual received waveform
void drawWaveform(void)
{
    int history[SAMPLE_COUNT];

    // Copy samples in chronological order
    pthread_mutex_lock(&dataLock);

    for (int i = 0; i < SAMPLE_COUNT; i++)
    {
        int index =
            (sampleIndex + i) % SAMPLE_COUNT;

        history[i] = samples[index];
    }

    pthread_mutex_unlock(&dataLock);

    // Clear only the graph area
    fillRect(GRAPH_LEFT, GRAPH_HIGH,
             GRAPH_RIGHT, GRAPH_LOW,
             BACKGROUND);

    drawGrid();

    int width = GRAPH_RIGHT - GRAPH_LEFT;

    int previousState = history[0];

    int previousY = previousState
                  ? GRAPH_HIGH
                  : GRAPH_LOW;

    int segmentStart = GRAPH_LEFT;

    for (int i = 1; i < SAMPLE_COUNT; i++)
    {
        int x = GRAPH_LEFT +
            i * width / (SAMPLE_COUNT - 1);

        int state = history[i];

        int y = state ? GRAPH_HIGH : GRAPH_LOW;

        if (state != previousState)
        {
            // Horizontal signal
            drawLine(segmentStart, previousY,
                     x, previousY,
                     WAVE_COLOR);

            // Vertical transition
            drawLine(x, previousY,
                     x, y,
                     WAVE_COLOR);

            segmentStart = x;
            previousY = y;
            previousState = state;
        }
    }

    // Final horizontal segment
    drawLine(segmentStart, previousY,
             GRAPH_RIGHT, previousY,
             WAVE_COLOR);
}

int main(void)
{
    pynq_init();

    signal(SIGINT, stop_program);

    // Configure the actual sensor input
    gpio_set_direction(IO_AR4, GPIO_DIR_INPUT);

    // Initialize the LCD
    display_init(&display);

    InitFontx(smallFont, "small.FNT", "");
    InitFontx(largeFont, "large.FNT", "");

    displaySetFontDirection(
        &display, TEXT_DIRECTION180);

    drawInterface();

    printf("Live Heartbeat Monitor\n");
    printf("Sensor input: AR4\n");
    printf("Sampling target: 100 Hz\n");
    printf("Press Ctrl+C to stop\n\n");

    // Start independent heartbeat sampling
    pthread_t samplingThread;

    if (pthread_create(&samplingThread,
                       NULL,
                       sampleHeartbeat,
                       NULL) != 0)
    {
        printf("Could not start sampling thread\n");

        display_destroy(&display);
        pynq_destroy();

        return 1;
    }

    long long lastDisplayUpdate = 0;

    while (running)
    {
        drawWaveform();

        long long now = millis();

        if (now - lastDisplayUpdate >= BPM_REFRESH)
        {
            updateMeasurements();

            lastDisplayUpdate = now;
        }

        sleep_msec(GRAPH_REFRESH);
    }

    // Stop sampling before releasing hardware
    pthread_join(samplingThread, NULL);

    displayFillScreen(&display, RGB_BLACK);

    display_destroy(&display);
    pynq_destroy();

    pthread_mutex_destroy(&dataLock);

    printf("Heartbeat monitor stopped\n");

    return 0;
}

