#ifndef RYB_DISPLAY_H
#define RYB_DISPLAY_H

// Include once, after struct controller. Designed for one 240 x 240 screen.
#include <libpynq.h>
#include <math.h>
#include <stdio.h>
#include <string.h>

enum lcd_colour {
    RYB_INK = 0x0862, RYB_TILE = 0x1125, RYB_LABEL = 0x9DB9, RYB_PAPER = 0xF7DF,
    RYB_TEAL = 0x2592, RYB_MINT = 0x5F19, RYB_AMBER = 0xFD48, RYB_CORAL = 0xFB8D
};

// Five columns per character. The low bit is the top pixel.
// Keeping the small font here avoids opening a font file on the PYNQ.
static const unsigned char lcd_font[128][5] = {
    ['0']={62,81,73,69,62}, ['1']={0,66,127,64,0}, ['2']={98,81,73,73,70},
    ['3']={34,65,73,73,54}, ['4']={24,20,18,127,16}, ['5']={47,73,73,73,49},
    ['6']={62,73,73,73,50}, ['7']={1,1,113,9,7}, ['8']={54,73,73,73,54},
    ['9']={38,73,73,73,62}, ['-']={8,8,8,8,8}, ['+']={8,8,62,8,8},
    ['/']={96,16,8,4,3}, ['%']={99,19,8,100,99}, ['.']={0,96,96,0,0},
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

static void lcdText(display_t *lcd, int x, int y, const char *text, int colour) {
    for (int i = 0; text[i] != '\0'; i++) {
        const unsigned char *letter = lcd_font[(unsigned char)text[i]];
        for (int col = 0; col < 5; col++) {
            for (int row = 0; row < 7; row++) {
                if (letter[col] & (1 << row)) {
                    int left = x + 12 * i + 2 * col;
                    int top = y + 2 * row;
                    displayDrawFillRect(lcd, left, top, left + 1, top + 1, colour);
                }
            }
        }
    }
}

static void startDisplay(display_t *lcd) {
    display_init(lcd);
    displayFillScreen(lcd, RYB_INK);
    displayDrawFillRect(lcd, 8, 29, 231, 29, RYB_TILE);
    displayDrawFillRect(lcd, 8, 189, 231, 189, RYB_TILE);

    char label[3] = "F1";
    for (int i = 0; i < 5; i++) {
        label[1] = '1' + i;
        label[0] = 'F';
        lcdText(lcd, 43 + 40 * i, 36, label, RYB_LABEL);
        label[0] = 'A';
        lcdText(lcd, 5, 60 + 26 * i, label, RYB_LABEL);
    }

    lcdText(lcd, 23, 197, "BPM", RYB_LABEL);
    lcdText(lcd, 91, 197, "CRY %", RYB_LABEL);
    lcdText(lcd, 171, 197, "BPM/S", RYB_LABEL);
}

// Only repaint cells whose appearance has changed since the previous call.
static void drawMatrix(display_t *lcd, const struct controller *baby) {
    // Step numbers are discovery order, not stress levels.
    static int previous[5][5];
    int cells[5][5] = {0};

    for (int i = 0; i <= baby->knownDepth && i < 9; i++) {
        if (i == 0 && baby->path[0].bpm == 0) continue;  // Waiting for K9
        struct position p = baby->path[i].position;
        if (p.frequency < 1 || p.frequency > 5 || p.amplitude < 1 || p.amplitude > 5) continue;
        cells[p.amplitude - 1][p.frequency - 1] = i + 1;
    }

    for (int a = 0; a < 5; a++) {
        for (int f = 0; f < 5; f++) {
            int step = cells[a][f];
            bool current = baby->command.frequency == f + 1 && baby->command.amplitude == a + 1;
            if (baby->current_state == FAULT) current = false;

            int appearance = 1 + step + (current ? 10 : 0);
            if (previous[a][f] == appearance) continue;
            previous[a][f] = appearance;

            int x = 54 + 40 * f;
            int y = 67 + 26 * a;
            int colour = step ? RYB_TEAL : RYB_TILE;
            if (current) colour = RYB_AMBER;
            displayDrawFillRect(lcd, x - 18, y - 11, x + 17, y + 10, colour);

            if (current) {
                displayDrawFillCircle(lcd, x, y, 7, RYB_INK);
                displayDrawFillCircle(lcd, x, y, 3, RYB_AMBER);
            } else if (step) {
                char number[] = {(char)('0' + step), '\0'};
                lcdText(lcd, x - 5, y - 7, number, RYB_INK);
            } else if (a == 0 && f == 0) {
                displayDrawCircle(lcd, x, y, 6, RYB_MINT);
            }
        }
    }
}

static void updateDisplay(display_t *lcd, const struct controller *baby) {
    static const char *states[] = {
        [INITIALIZATION] = "STARTING", [PATHFINDING] = "CHOOSING",
        [OBSERVATION] = "OBSERVING", [PANIC_RECOVERY] = "RECOVERY",
        [RETURN_PREVIOUS_STEP] = "RETURNING", [MAINTAIN] = "MAINTAIN",
        [FAULT] = "FAULT"
    };
    static char last_title[24];
    static char last_value[3][12];
    char title[24];
    const char *state = states[baby->current_state];
    int colour = RYB_MINT;

    if (baby->current_state == FAULT) {
        colour = RYB_CORAL;
        snprintf(title, sizeof title, "FAULT");
    } else {
        if (!baby->initialized) state = "PAUSED";
        if (!baby->initialized || baby->current_state == PANIC_RECOVERY) colour = RYB_AMBER;
        snprintf(title, sizeof title, "%-11s F%d A%d", state, baby->command.frequency, baby->command.amplitude);
    }

    if (strcmp(title, last_title) != 0) {
        displayDrawFillRect(lcd, 8, 6, 233, 23, RYB_INK);
        lcdText(lcd, 9, 8, title, colour);
        strcpy(last_title, title);
    }

    drawMatrix(lcd, baby);

    char values[3][12] = {"--", "--", "--"};
    if (baby->heartbeat_available && baby->current_bpm >= 60 && baby->current_bpm <= 240) snprintf(values[0], 12, "%.0f", baby->current_bpm);
    if (baby->crying_available && baby->current_crying >= 0 && baby->current_crying <= 100) snprintf(values[1], 12, "%.0f", baby->current_crying);
    if (baby->heartbeat_available && isfinite(baby->bpm_derivative)) {
        if (fabsf(baby->bpm_derivative) < 0.05f) strcpy(values[2], "0.0");
        else snprintf(values[2], 12, "%+.1f", baby->bpm_derivative);
        if (strlen(values[2]) > 6) strcpy(values[2], "RANGE");
    }

    for (int i = 0; i < 3; i++) {
        if (strcmp(values[i], last_value[i]) == 0) continue;
        int centre = 40 + 80 * i;
        int left = centre - 6 * (int)strlen(values[i]) + 1;
        displayDrawFillRect(lcd, centre - 37, 215, centre + 36, 233, RYB_INK);
        lcdText(lcd, left, 217, values[i], RYB_PAPER);
        strcpy(last_value[i], values[i]);
    }
}

#endif
