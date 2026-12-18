#ifndef RYB_DISPLAY_H
#define RYB_DISPLAY_H

// Include once, after struct controller. Designed for one 240 x 240 screen.
// Same two calls as before: startDisplay(&lcd) once, then updateDisplay(&lcd, &baby) every loop.
//
//   y   0-31   what the controller is doing, and the F/A command (bar below: time used for this test)
//   y  38-176  the matrix, with the path found so far, next to BPM, crying and run time
//   y 186-235  stress now, and stress since the start
#include <libpynq.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

uint64_t getTimeMilliseconds(void); // Defined in the main program

enum lcd_colour {
    RYB_INK = 0x0862, RYB_TILE = 0x1125, RYB_LABEL = 0x9DB9, RYB_PAPER = 0xF7DF,
    RYB_MINT = 0x5F19, RYB_AMBER = 0xFD48, RYB_CORAL = 0xFB8D
};

// One colour per stress level, calm to panic. Index 0 is K1, index 8 is K9.
// The matrix, the stress number and the graph all use this scale.
static const uint16_t stress_colour[9] = {
    0x5F19, 0x5EB4, 0x8EAF, 0xBEAC, 0xEE6A, 0xFD89, 0xFC8A, 0xFBCB, 0xF30D
};

// Five columns per character. The low bit is the top pixel.
// Keeping the small font here avoids opening a font file on the PYNQ.
static const unsigned char lcd_font[128][5] = {
    ['0']={62,81,73,69,62}, ['1']={0,66,127,64,0}, ['2']={98,81,73,73,70},
    ['3']={34,65,73,73,54}, ['4']={24,20,18,127,16}, ['5']={47,73,73,73,49},
    ['6']={62,73,73,73,50}, ['7']={1,1,113,9,7}, ['8']={54,73,73,73,54},
    ['9']={38,73,73,73,62}, ['-']={8,8,8,8,8}, ['%']={99,19,8,100,99},
    [':']={0,54,54,0,0}, ['?']={2,1,81,9,6},
    ['A']={126,9,9,9,126}, ['B']={127,73,73,73,54}, ['C']={62,65,65,65,34},
    ['D']={127,65,65,65,62}, ['E']={127,73,73,73,65}, ['F']={127,9,9,9,1},
    ['G']={62,65,73,73,122}, ['H']={127,8,8,8,127}, ['I']={0,65,127,65,0},
    ['J']={32,64,65,63,1}, ['K']={127,8,20,34,65}, ['L']={127,64,64,64,64},
    ['M']={127,2,12,2,127}, ['N']={127,4,8,16,127}, ['O']={62,65,65,65,62},
    ['P']={127,9,9,9,6}, ['Q']={62,65,81,33,94}, ['R']={127,9,25,41,70},
    ['S']={38,73,73,73,50}, ['T']={1,1,127,1,1}, ['U']={63,64,64,64,63},
    ['V']={31,32,64,32,31}, ['W']={127,32,24,32,127}, ['X']={99,20,8,20,99},
    ['Y']={3,4,120,4,3}, ['Z']={97,81,73,69,67}
};

// Each character is 5 x 7 dots of size x size pixels, plus one empty column.
static void lcdText(display_t *lcd, int x, int y, int size, const char *text, int colour) {
    for (int i = 0; text[i] != '\0'; i++) {
        const unsigned char *letter = lcd_font[(unsigned char)text[i] & 127];
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if (!(letter[col] & (1 << row))) continue;
                int first = row;
                while (row < 6 && (letter[col] & (1 << (row + 1)))) row++; // One rectangle per vertical stroke
                int left = x + size * (6 * i + col);
                displayDrawFillRect(lcd, left, y + size * first, left + size - 1, y + size * (row + 1) - 1, colour);
            }
        }
    }
}

// Repaint a text field only when its text or colour differs from what is on the screen.
struct lcd_field {
    char text[12];
    int colour;
};

static void lcdField(display_t *lcd, struct lcd_field *old, int x, int y, int size, int width, const char *text, int colour) {
    if (strcmp(old->text, text) == 0 && old->colour == colour) return;
    displayDrawFillRect(lcd, x, y, x + width - 1, y + 7 * size - 1, RYB_INK);
    lcdText(lcd, x, y, size, text, colour);
    snprintf(old->text, sizeof old->text, "%s", text);
    old->colour = colour;
}

static int stressColour(float stress) {
    int level = (int)lroundf((stress - 10.0f) / 11.25f); // 10-100% spread over K1-K9
    if (level < 0) level = 0;
    if (level > 8) level = 8;
    return stress_colour[level];
}

static void startDisplay(display_t *lcd) {
    display_init(lcd);
    displayFillScreen(lcd, RYB_INK);

    char label[3] = "F1";
    for (int i = 0; i < 5; i++) {
        label[1] = '1' + i;
        label[0] = 'F';
        lcdText(lcd, 28 + 29 * i, 38, 2, label, RYB_LABEL);
        label[0] = 'A';
        lcdText(lcd, 1, 59 + 25 * i, 2, label, RYB_LABEL);
    }

    lcdText(lcd, 181, 138, 2, "TIME", RYB_LABEL);
    lcdText(lcd, 4, 186, 2, "STRESS", RYB_LABEL);
    lcdText(lcd, 78, 221, 2, "%", RYB_LABEL);
    displayDrawFillRect(lcd, 98, 236, 233, 236, RYB_LABEL); // Bottom line of the graph
}

// The top bar. Its colour is the overall status: grey-blue working, amber attention, coral trouble, mint calm.
static void drawStatus(display_t *lcd, const struct controller *baby) {
    static const char *states[] = {
        [INITIALIZATION] = "STARTING", [PATHFINDING] = "CHOOSING",
        [OBSERVATION] = "TESTING", [PANIC_RECOVERY] = "PANIC",
        [RETURN_PREVIOUS_STEP] = "GOING BACK", [MAINTAIN] = "CALM",
        [FAULT] = "FAULT"
    };
    static char last_title[24];
    static int last_bar = -1;
    static enum state before_fault = INITIALIZATION;
    char title[24];
    int colour = RYB_LABEL;

    if (baby->current_state == FAULT) {
        colour = RYB_CORAL;
        snprintf(title, sizeof title, "FAULT: %s", states[before_fault]); // Which step failed
    } else {
        const char *state = states[baby->current_state];
        before_fault = baby->current_state;

        if (baby->current_state == MAINTAIN) colour = RYB_MINT;
        if (baby->current_state == RETURN_PREVIOUS_STEP) colour = RYB_AMBER;
        if (baby->current_state == PANIC_RECOVERY) colour = RYB_CORAL;
        if (!baby->initialized) {
            state = baby->command.frequency == 0 ? "WAITING" : "NO SIGNAL";
            colour = RYB_AMBER;
        }

        if (baby->command.frequency == 0) snprintf(title, sizeof title, "%s", state); // No command sent yet
        else snprintf(title, sizeof title, "%-13s F%d A%d", state, baby->command.frequency % 10, baby->command.amplitude % 10);
    }

    if (strcmp(title, last_title) != 0) {
        displayDrawFillRect(lcd, 0, 0, 239, 27, colour);
        lcdText(lcd, 6, 7, 2, title, RYB_INK);
        strcpy(last_title, title);
    }

    // Fills up while a cell is tested. Full means: no change seen, so this is the wrong direction.
    uint64_t limit = 0;
    if (baby->current_state == OBSERVATION) limit = NO_CHANGE_WAIT;
    if (baby->current_state == PANIC_RECOVERY && baby->command.frequency == 5 && baby->command.amplitude == 5) limit = PANIC_WAIT;

    int bar = 0;
    if (limit > 0) bar = baby->last_rocking_change_time >= limit ? 30 : (int)(30 * baby->last_rocking_change_time / limit);
    if (bar == last_bar) return;
    if (bar < 30) displayDrawFillRect(lcd, 8 * bar, 28, 239, 31, RYB_TILE);
    if (bar > 0) displayDrawFillRect(lcd, 0, 28, 8 * bar - 1, 31, RYB_PAPER);
    last_bar = bar;
}

// Only repaint cells whose appearance has changed since the previous call.
static void drawMatrix(display_t *lcd, const struct controller *baby) {
    static int previous[5][5];
    static bool rejected[5][5];
    static int joined; // Number of path connections already drawn
    static enum state last_state = INITIALIZATION;
    static struct position last_command;

    // Going back after a test means the tested cell was a dead end
    if (last_state == OBSERVATION && baby->current_state == RETURN_PREVIOUS_STEP) {
        rejected[last_command.amplitude - 1][last_command.frequency - 1] = true;
    }
    last_state = baby->current_state;
    last_command = baby->command;

    // There is exactly one path K9, K8, ..., K1, so step i on the path has level K(9-i)
    int cells[5][5] = {0};
    int known = baby->path[0].bpm == 0 ? -1 : baby->knownDepth; // -1: still waiting for K9
    for (int i = 0; i <= known && i < 9; i++) {
        struct position p = baby->path[i].position;
        if (p.frequency < 1 || p.frequency > 5 || p.amplitude < 1 || p.amplitude > 5) continue;
        cells[p.amplitude - 1][p.frequency - 1] = 9 - i;
    }

    for (int a = 0; a < 5; a++) {
        for (int f = 0; f < 5; f++) {
            int level = cells[a][f];
            bool current = baby->command.frequency == f + 1 && baby->command.amplitude == a + 1;

            int appearance = 1 + level + (current ? 10 : 0) + (rejected[a][f] ? 20 : 0);
            if (previous[a][f] == appearance) continue;
            previous[a][f] = appearance;

            int x = 26 + 29 * f;
            int y = 56 + 25 * a;
            int fill = level ? stress_colour[level - 1] : RYB_TILE;
            if (current) fill = RYB_PAPER; // White cell: what the cradle is doing now
            displayDrawFillRect(lcd, x, y, x + 25, y + 20, fill);

            if (level) {
                char name[] = {'K', (char)('0' + level), '\0'};
                lcdText(lcd, x + 2, y + 4, 2, name, RYB_INK);
            } else if (current) {
                lcdText(lcd, x + 8, y + 4, 2, "?", RYB_INK);
            } else if (rejected[a][f]) {
                displayDrawFillRect(lcd, x + 8, y + 9, x + 17, y + 11, RYB_LABEL); // Dash: tried, no improvement
            } else if (a == 0 && f == 0) {
                lcdText(lcd, x + 2, y + 4, 2, "K1", RYB_MINT); // The goal is always F1 A1
            }
        }
    }

    // Join neighbouring path cells so the route reads as one line
    for (; joined < known && joined < 8; joined++) {
        struct position from = baby->path[joined].position;
        struct position to = baby->path[joined + 1].position;
        int x = 26 + 29 * (to.frequency - 1);
        int y = 56 + 25 * (to.amplitude - 1);
        if (from.frequency != to.frequency) displayDrawFillRect(lcd, x + 26, y + 7, x + 28, y + 13, stress_colour[8 - joined]);
        else displayDrawFillRect(lcd, x + 9, y + 21, x + 16, y + 24, stress_colour[8 - joined]);
    }
}

// One column of the graph, 136 columns wide and 50 pixels high for 0-100%.
static void drawColumn(display_t *lcd, int column, int stress) {
    int x = 98 + column;
    displayDrawFillRect(lcd, x, 186, x, 235, RYB_INK);
    if (stress > 0) {
        int top = 235 - stress * 49 / 100;
        displayDrawFillRect(lcd, x, top, x, 235, RYB_TILE);
        displayDrawFillRect(lcd, x, top, x, top + 2 > 235 ? 235 : top + 2, stressColour(stress));
    }
}

// Stress since the start. When the graph is full, it is squeezed to half its width,
// so the whole run always stays visible.
static void drawGraph(display_t *lcd, float stress, uint64_t elapsed) {
    static unsigned char history[136]; // 0 means no measurement
    static int used = 0;
    static uint64_t period = 1000;

    if (elapsed < (uint64_t)used * period) return;

    if (used == 136) {
        for (int i = 0; i < 68; i++) history[i] = history[2 * i] > history[2 * i + 1] ? history[2 * i] : history[2 * i + 1];
        used = 68;
        period *= 2;
        displayDrawFillRect(lcd, 98, 186, 233, 235, RYB_INK);
        for (int i = 0; i < used; i++) drawColumn(lcd, i, history[i]);
    }

    history[used] = isfinite(stress) ? (unsigned char)lroundf(stress) : 0;
    drawColumn(lcd, used, history[used]);
    used++;
}

static void updateDisplay(display_t *lcd, const struct controller *baby) {
    static struct lcd_field bpm_label, bpm_value, cry_label, cry_value, time_value, stress_value;
    static uint64_t start_time = 0;
    static uint64_t elapsed = 0;
    char text[12];

    drawStatus(lcd, baby);
    drawMatrix(lcd, baby);

    // A coral label means that this sensor is not delivering
    lcdField(lcd, &bpm_label, 181, 38, 2, 58, "BPM", baby->heartbeat_available ? RYB_LABEL : RYB_CORAL);
    strcpy(text, "--");
    if (baby->heartbeat_available && baby->current_bpm >= 0 && baby->current_bpm < 1000) snprintf(text, sizeof text, "%.0f", baby->current_bpm);
    lcdField(lcd, &bpm_value, 181, 56, 3, 54, text, RYB_PAPER);

    lcdField(lcd, &cry_label, 181, 88, 2, 58, "CRY %", baby->crying_available ? RYB_LABEL : RYB_CORAL);
    strcpy(text, "--");
    if (baby->crying_available && baby->current_crying >= 0 && baby->current_crying <= 100) snprintf(text, sizeof text, "%.0f", baby->current_crying);
    lcdField(lcd, &cry_value, 181, 106, 3, 54, text, RYB_PAPER);

    // The clock starts with the first motor command and stops when the baby is calm
    if (baby->command.frequency != 0 && start_time == 0) start_time = getTimeMilliseconds();
    uint64_t running = start_time == 0 ? 0 : getTimeMilliseconds() - start_time;
    if (baby->current_state != MAINTAIN) elapsed = running;
    unsigned seconds = (unsigned)(elapsed / 1000) % 6000;
    snprintf(text, sizeof text, "%02u:%02u", seconds / 60, seconds % 60);
    lcdField(lcd, &time_value, 181, 156, 2, 58, text, RYB_PAPER);

    float stress = baby->current_stress_level;
    if (!baby->initialized || !isfinite(stress) || stress <= 0) stress = NAN;
    if (stress > 100) stress = 100;
    if (isfinite(stress)) snprintf(text, sizeof text, "%.0f", stress);
    else strcpy(text, "--");
    lcdField(lcd, &stress_value, 4, 207, 4, 70, text, isfinite(stress) ? stressColour(stress) : RYB_PAPER);

    if (start_time != 0) drawGraph(lcd, stress, running);
}

#endif
