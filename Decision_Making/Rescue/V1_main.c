/*
   ROCK YOUR BABY - RESCUE DEMO of the decision making submodule

   Runs on one PYNQ with only the display attached: no I2C, no sensors, no motors.
   A simulated baby (PART 1) replaces the other submodules. The decision making code (PART 2)
   is copied unchanged from the real program. It only receives BPM and crying, never the matrix.

   BTN0  skip the first screen / start again with the next matrix
   BTN1  disturb the baby: stress jumps to 100% and the algorithm has to recover

   If you change PART 2 or the parameters in the real program, change them here too.
*/

#define _POSIX_C_SOURCE 200809L
#include <libpynq.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <time.h>
#include <unistd.h>

// 1 = real time (a run takes about 1.5 minutes), 2 = twice as fast. The decisions stay the same.
#define DEMO_SPEED 1

#define CALM_BPM 64.0f
#define CALM_CRY 16.0f

// Below are the parameters to test on the baby (which is to be changed accordingly) to match with how the baby system works.

#define SAMPLE_INTERVAL 200   // time interval between samples in ms
#define MIN_RESPONSE 2000     // minimum wait time before evaluating a response
#define NO_CHANGE_WAIT 8000   // Minimum time delay required before concluding no change occured stress level in the system.
#define STABILITY_TIME 2000   // Time delay until we can definitively say measurements are stable
#define MAX_OBSERVATION 25000 // Max response time delay for making a decision (if system is not stable before that, we're doing something wrong)
#define PANIC_WAIT 10000      // Time delay for waiting under panic block
#define MAX_RECOVERIES 3      // Maximum number of panic recovery attempts (to avoid us from being in an infinite loop if we fail to find the correct pathway)

// FIX 2: the old thresholds (2, 1, 3 BPM) were inside normal measurement noise. Check these against real readings.
#define BPM_CHANGE_THRESHOLD 8.0f    // A minimum threshold for us to consider a change in stress level
#define BPM_STABILITY_THRESHOLD 5.0f // The maximum tolerated variation from our stability reference for us to consider the measurements still stable
#define BPM_MATCH_THRESHOLD 8.0f     // Tolerance for matching previously recorded BPM values when attemping recovery from panic block or jump from K9
#define CRY_MATCH_THRESHOLD 8.0f     // same as the bpm one but for crying level
#define CRY_CHANGE_THRESHOLD 8.0f    // A minimum threshold for us to consider a change in stress level for change in crying level
#define CRY_STABILITY_THRESHOLD 5.0f
#define BPM_MARGIN 10 // Readings this far outside 60-240 are noise, not errors
#define AGREE_THRESHOLD 6.0f // Largest stress difference (in %) at which heartbeat and crying tell the same story

struct position {
    int frequency; // We are defining a structure with following characterisations instead of having to make new variables for each
    int amplitude;
};

struct pathstep {             // Structure allows us to create of type struct pathstep which contains the BPM and crying level as well as the coodinates which are accessed from another structure (Position)
    struct position position; // We can access struct position's data
    float bpm;                // to record what values of measurements were present for a position in the matrix which helps us in attemping recovery in case of panic block or jump
    float crying;
};

/* we use enumerations here as a way to keep track of what task we are doing as of now instead of using int state for values that correspond to different tasks (this does the same without us having to do it manually)*/

enum state {

    INITIALIZATION, // records state for getting values in the beginning from other sub groups at F5 and A5
    PATHFINDING,
    OBSERVATION,          // state for any point where we're observing if change has led to change or not to help us make our decision through the matrix
    PANIC_RECOVERY,       // If we've got panic block or jump and back at K9 and are recovering back to the last position in the matrix
    RETURN_PREVIOUS_STEP, // This state is to return back if change either by F-1 or A-1 leads to no change or worse stress, then we return back to the last position and try the other neighbouring position in the matrix (only positions considered are up and down)
    MAINTAIN,             // State to maintain if we've reached K1 with F1 and A1
    FAULT                 // If something goes wrong in the algorithm and it continuosly doesn't work, instead of having an infinite loop of failed attempts, we can do something else.
};

struct controller {
    struct pathstep path[9]; // allows us to create an array of type struct pathstep which contains the characteristic variables of pathstep and position
    int depth;               // a characteristic variable for how far along the correct path we are currently on
    int knownDepth;          // How far along the correct path have we previously discovered (for backlog purposes)

    struct position command; // we are storing a characteristic variable of type struct position (storing F and A) and this variable is for the next command (or decision) to calm the baby

    bool freq_tried; // purpose of these variables is to remember which direction we have already attempted in our current matrix position (up or left)
    bool amp_tried;

    int recoveries; // to keep track of how many times we are going into panic block or jump and attempting recovery (this works as a prevention in case our program fails to find a correct path and is in a constant loop which is killed by MAX_RECOVERIES = 3)

    float current_bpm; // These two variables hold the current BPM and crying level
    float current_crying;
    float current_stress_level;

    float baseline_bpm; // These two variables are recorded just before changing the rocking motion (F or A) to be able to compare this with the new values to check if it lead to a decrease or not
    float baseline_crying;

    float stability_reference_bpm;    // These two variables are a stability reference to see if a change in F or A is still changing BPM and crying or if it has become stable (which would allow us to further evaluate what to do next)
    float stability_reference_crying; // unlike baseline variables, stability reference should update if the values were to deviate from the baseline

    /* uint is an integer data type same as int but stores only non negative numbers*/

    bool initialized; // To check if we have recieved a first sample of measurements from the heartbeat and crying subgroup

    enum state current_state;

    float previous_bpm;    // These two variables are to store the previous values of BPM and crying to be able to calculate the derivative of stress change
    float previous_crying; // (we need the previous values to compare with the current values to see how much the stress is changing)

    float bpm_derivative; // These two variables are to store the derivative of stress change for both BPM and crying
    float crying_derivative;

    // -- COMMUNICATION PROTOCOL VARIABLES --

    uint16_t last_heartbeat_sequence;
    uint16_t last_crying_sequence;

    uint64_t last_heartbeat_update;
    uint64_t last_crying_update;

    bool heartbeat_available;
    bool crying_available;

    bool new_heartbeat;
    bool new_crying;

    bool heartbeat_seen;
    bool crying_seen;

    float heartbeat_time_difference;
    float crying_time_difference;

    // Timing variables
    uint64_t last_rocking_change_time; // FIX 1: was declared twice. Time in ms since we last changed F or A
    uint64_t time_since_stability;

    uint64_t rocking_change_timestamp;
    uint64_t stability_start_time;

    uint64_t stability_heartbeat_update;
    uint64_t stability_crying_update;
};

#include "ryb_display.h"

// Forward declarations for functions that are called earlier so that we dont have to rearrange the order of the functions

void updateStabilityReference(struct controller *baby);
bool is_stable(struct controller *baby);
bool is_calm(struct controller *baby);
bool is_panic(struct controller *baby);
bool sensors_agree(struct controller *baby);
bool new_cell(struct controller *baby);
void correct_cell(struct controller *baby);
void incorrect_cell(struct controller *baby);
void start_panic_recovery(struct controller *baby);

// Time in the demo. Everything uses this clock, so DEMO_SPEED speeds up the baby and the algorithm together.
uint64_t getTimeMilliseconds(void) {
    struct timespec current_time;

    if (clock_gettime(CLOCK_MONOTONIC, &current_time) != 0) {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }

    return ((uint64_t)current_time.tv_sec * 1000 + (uint64_t)current_time.tv_nsec / 1000000) * DEMO_SPEED;
}

// ============================================================================
// PART 1: THE SIMULATED BABY (replaces the heartbeat, crying and motor submodules)
// ============================================================================

#define NUM_MATRICES 3

// K level of every cell. Rows are A1 to A5 from top to bottom, columns are F1 to F5 from left to right.
static const int matrices[NUM_MATRICES][5][5] = {
    { // Figure 4 of the project document
        {1, 2, 3, 7, 9},
        {5, 4, 4, 6, 9},
        {6, 5, 5, 6, 9},
        {9, 8, 7, 7, 9},
        {9, 9, 8, 8, 9}},
    { // Figure 4 with F and A swapped
        {1, 5, 6, 9, 9},
        {2, 4, 5, 8, 9},
        {3, 4, 5, 7, 8},
        {7, 6, 6, 7, 8},
        {9, 9, 9, 9, 9}},
    { // A different route
        {1, 2, 4, 5, 9},
        {3, 3, 4, 5, 9},
        {8, 7, 6, 6, 8},
        {9, 8, 7, 7, 8},
        {9, 9, 9, 9, 9}}};

// The document does not give these values, so they are assumptions
#define LEVEL_STEP 11.25f       // K1 = 10%, K9 = 100%, evenly spaced
#define PANIC_DISTANCE 17.0f    // Further than this from the cell's own level: panic (figure 3)
#define RESPONSE_DELAY 500      // ms before a new rocking motion has any effect
#define RESPONSE_TIME 1000.0f   // ms time constant of the stress change
#define HEARTBEAT_DELAY 1500    // ms that the heartbeat runs behind the stress
#define BPM_NOISE 1.0f          // Measurement noise, plus or minus
#define CRY_NOISE 1.0f

#define SIM_STEP 20 // ms
#define DELAY_STEPS (HEARTBEAT_DELAY / SIM_STEP)

static struct {
    int matrix;                        // Which matrix is in use
    float stress;                      // True stress level, hidden from the algorithm
    float stress_history[DELAY_STEPS]; // Makes the heartbeat run behind
    int history_index;
    struct position rocking;           // Current motion of the simulated cradle
    uint64_t rocking_time;             // When that motion started
    uint64_t time;                     // Simulated up to this moment
} sim;

static float noise(float size) {
    return size * (2.0f * (float)rand() / (float)RAND_MAX - 1.0f);
}

static void startBaby(int matrix) {
    sim.matrix = matrix;
    sim.stress = 100.0f;
    for (int i = 0; i < DELAY_STEPS; i++) sim.stress_history[i] = 100.0f;
    sim.rocking = (struct position){5, 5};
    sim.time = getTimeMilliseconds();
    sim.rocking_time = sim.time;
    srand(1); // The same noise every run, so the demo is repeatable
}

// --Function that lets the baby react to the rocking motion (chapter 3 of the document)--
static void simulateBaby(void) {
    uint64_t current_time = getTimeMilliseconds();

    while (sim.time + SIM_STEP <= current_time) {
        sim.time += SIM_STEP;

        int level = matrices[sim.matrix][sim.rocking.amplitude - 1][sim.rocking.frequency - 1];
        float target = 10.0f + LEVEL_STEP * (float)(level - 1); // Sopt of this cell

        if (fabsf(sim.stress - target) > PANIC_DISTANCE) {
            target = 100.0f; // Panic block or panic jump
        }

        if (sim.time >= sim.rocking_time + RESPONSE_DELAY) {
            sim.stress += (target - sim.stress) * SIM_STEP / RESPONSE_TIME;
        }

        sim.stress_history[sim.history_index] = sim.stress;
        sim.history_index = (sim.history_index + 1) % DELAY_STEPS;
    }
}

// --Replaces the I2C readings. Figures 1 and 2 turn stress into BPM and crying--
void updateCommunication(struct controller *baby) {
    simulateBaby();
    uint64_t current_time = getTimeMilliseconds();

    baby->new_heartbeat = false;
    baby->new_crying = false;

    if (!baby->heartbeat_available || current_time - baby->last_heartbeat_update >= 1000) {
        float delayed_stress = sim.stress_history[sim.history_index]; // Oldest value
        float bpm = roundf(2.0f * delayed_stress + 40.0f + noise(BPM_NOISE));

        baby->heartbeat_time_difference = baby->heartbeat_available ? (current_time - baby->last_heartbeat_update) / 1000.0f : 0.0f;
        baby->previous_bpm = baby->current_bpm;
        baby->current_bpm = fminf(240.0f, fmaxf(60.0f, bpm));
        baby->last_heartbeat_update = current_time;
        baby->heartbeat_available = true;
        baby->new_heartbeat = true;
    }

    if (!baby->crying_available || current_time - baby->last_crying_update >= 500) {
        float crying = fminf(100.0f, fmaxf(10.0f, 2.25f * sim.stress - 12.5f)) + noise(CRY_NOISE);

        baby->crying_time_difference = baby->crying_available ? (current_time - baby->last_crying_update) / 1000.0f : 0.0f;
        baby->previous_crying = baby->current_crying;
        baby->current_crying = fminf(100.0f, fmaxf(0.0f, crying));
        baby->last_crying_update = current_time;
        baby->crying_available = true;
        baby->new_crying = true;
    }
}

// --Replaces the motor PYNQ: the simulated cradle always confirms--
bool SendMotorCommand(int frequency, int amplitude) {
    if (frequency < 1 || frequency > 5 || amplitude < 1 || amplitude > 5) {
        printf("ERROR: Invalid motor command.\n");
        return false;
    }

    simulateBaby(); // Finish the old motion first
    sim.rocking = (struct position){frequency, amplitude};
    sim.rocking_time = getTimeMilliseconds();

    printf("Simulated cradle: F%d A%d\n", frequency, amplitude);
    return true;
}

// ============================================================================
// PART 2: DECISION MAKING (unchanged from the real program)
// ============================================================================

// --Function to calculate derivative at two points in time (current and previous) for both BPM and crying to see how much the stress is changing--
float calculateDerivative(float current_value, float previous_value, float time_difference) {
    // Prevent division by zero or invalid time intervals
    if (time_difference <= 0.0f) {
        return NAN;
    }

    float derivative =
        (current_value - previous_value) / time_difference;

    return derivative;
}

// --This is a simple function to check if the stress has changed over our waiting period (MIN_RESPOND) and it does it using the baseline values of the previous time and the current values.--
bool is_stress_decreasing(struct controller *baby) {

    float bpm_decrease = baby->baseline_bpm - baby->current_bpm;
    float crying_decrease = baby->baseline_crying - baby->current_crying;
    bool bpm_improved = false;
    bool bpm_worsened = false;
    bool crying_improved = false;
    bool crying_worsened = false;

    if (bpm_decrease > BPM_CHANGE_THRESHOLD) {
        bpm_improved = true;
    } else if (bpm_decrease < -BPM_CHANGE_THRESHOLD) {
        bpm_worsened = true;
    }

    if (crying_decrease > CRY_CHANGE_THRESHOLD) {
        crying_improved = true;
    } else if (crying_decrease < -CRY_CHANGE_THRESHOLD) {
        crying_worsened = true;
    }

    return (bpm_improved || crying_improved) && !(bpm_worsened || crying_worsened); // Returns true if either BPM or crying has improved and neither has worsened
}

// --Function for calculating stress based on heartbeat input--
float stressfromHeartbeat(float bpm) {
    float stress_heartbeat = (bpm - 40.0f) / 2.0f;
    return stress_heartbeat;
}

// --Function for calculating stress based on crying input--
float stressfromCrying(float crying) {
    if (crying >= 95.0f) {
        return NAN;
    }

    float stress = (crying + 12.5f) / 2.25f;

    return fmaxf(10.0f, stress);
}

// --Function for updating current baby BPM and crying level--

void resetObservation(struct controller *baby) {
    baby->rocking_change_timestamp = getTimeMilliseconds();
    baby->last_rocking_change_time = 0;
    baby->time_since_stability = 0;
    baby->stability_start_time = 0;

    baby->stability_heartbeat_update = baby->last_heartbeat_update;
    baby->stability_crying_update = baby->last_crying_update;

    updateStabilityReference(baby);
}

// --Function for updating values of baby crying and BPM--
void updateValues(struct controller *baby) {
    // Calculate heartbeat derivative when a new measurement arrives
    if (baby->heartbeat_available && baby->new_heartbeat) {
        baby->bpm_derivative = calculateDerivative(baby->current_bpm, baby->previous_bpm, baby->heartbeat_time_difference);
    } else if (!baby->heartbeat_available) {
        baby->bpm_derivative = NAN;
    }

    // Calculate crying derivative when a new measurement arrives
    if (baby->crying_available && baby->new_crying) {
        baby->crying_derivative =
            calculateDerivative(baby->current_crying, baby->previous_crying, baby->crying_time_difference);
    } else if (!baby->crying_available) {
        baby->crying_derivative = NAN;
    }

    // Check whether at least one valid measurement is available
    baby->initialized = baby->heartbeat_available && baby->crying_available;
}

// --Function to determine baby stress level--
float determineStressLevel(const struct controller *baby) {
    float heartStress = NAN;
    float cryStress = NAN;

    if (baby->heartbeat_available) {
        heartStress = stressfromHeartbeat(baby->current_bpm);
    }

    if (baby->crying_available) {
        cryStress = stressfromCrying(baby->current_crying);
    }

    if (!isfinite(heartStress)) {
        return cryStress;
    }

    if (!isfinite(cryStress) || fabsf(heartStress - cryStress) > 6.0f) {
        return heartStress;
    }

    return 0.2f * heartStress + 0.8f * cryStress;
}

// --Function for updating baby stress reference values--
void updateStabilityReference(struct controller *baby) {
    baby->stability_reference_bpm = baby->current_bpm;
    baby->stability_reference_crying = baby->current_crying;
}

void Observation(struct controller *baby) {
    bool stable = is_stable(baby);

    if (baby->last_rocking_change_time < MIN_RESPONSE) {
        return;
    }

    // FIX 4: crying drops at once but the heartbeat follows later. Give it time to catch up before judging the cell
    if (!sensors_agree(baby) && baby->last_rocking_change_time < NO_CHANGE_WAIT) {
        return;
    }

    // Check for panic before determining whether the cell is correct
    if (stable && is_panic(baby)) {
        start_panic_recovery(baby);
    } else if (stable && is_stress_decreasing(baby)) {
        if (baby->depth >= 8) {
            baby->current_state = FAULT;
            return;
        }

        correct_cell(baby);
        baby->current_state = PATHFINDING;
    } else if (stable && baby->last_rocking_change_time >= NO_CHANGE_WAIT) {
        incorrect_cell(baby);
    } else if (baby->last_rocking_change_time >= MAX_OBSERVATION) {
        baby->current_state = FAULT;
    }
}

// --Function for finding path through the matrix--
void pathfinding(struct controller *baby) // This is the main function for the decision making algorithm which will be called in the main function and will be used to find the path through the matrix
{

    bool check = new_cell(baby); // Program for decisions for testing next neighbouring cell

    if (check == true) // if there are remaining cells to be tested, we will send the command to the motors and update the baseline values of BPM and crying to the current values so that we can compare them after the waiting period (MIN_RESPONSE) to see if the change has led to a decrease in stress level or not.
    {

        baby->baseline_bpm = baby->current_bpm;
        baby->baseline_crying = baby->current_crying;

        if (SendMotorCommand(baby->command.frequency, baby->command.amplitude)) {
            baby->last_rocking_change_time = 0;
            baby->time_since_stability = 0;
            resetObservation(baby); // Reset stability reference values to current values

            baby->current_state = OBSERVATION;
        } else {
            baby->current_state = FAULT;
        }
    } else { // check is false if there are no remaining cells to be tested, which means we have reached the end of the matrix and we will maintain the current position if it is K1 or return to the previous position if it is not K1.

        int frequency = baby->path[baby->depth].position.frequency;
        int amplitude = baby->path[baby->depth].position.amplitude;

        if (frequency == 1 && amplitude == 1 && is_calm(baby)) {
            baby->current_state = MAINTAIN;
        } else {
            baby->current_state = FAULT;
        }
    }
}

// --Function for checking if new cell has changed--
bool new_cell(struct controller *baby) {

    int frequency = baby->path[baby->depth].position.frequency;
    int amplitude = baby->path[baby->depth].position.amplitude;

    if (frequency > 1 && baby->freq_tried == false) {
        baby->command.frequency = frequency - 1;
        baby->command.amplitude = amplitude;

        baby->freq_tried = true;
        return true;
    } else if (amplitude > 1 && baby->amp_tried == false) {
        baby->command.amplitude = amplitude - 1;
        baby->command.frequency = frequency;

        baby->amp_tried = true;
        return true;
    } else {
        return false;
    }
}

// --Function for initializing frequency and amplitude of motors--
void initialization_FA(struct controller *baby) {
    baby->path[0].position.frequency = 5;
    baby->path[0].position.amplitude = 5;

    baby->command = baby->path[0].position;

    if (SendMotorCommand(baby->command.frequency, baby->command.amplitude)) {
        resetObservation(baby); // Reset stability reference values to current values
        baby->current_state = INITIALIZATION;
    } else {
        baby->current_state = FAULT;
        return;
    }
}

void initialization_observation(struct controller *baby) {
    if (baby->last_rocking_change_time >= MAX_OBSERVATION) {
        baby->current_state = FAULT;
        return;
    }

    if (!baby->initialized) {
        return;
    }

    bool stable = is_stable(baby);

    if (stable && baby->last_rocking_change_time >= MIN_RESPONSE) {
        baby->path[0].bpm = baby->current_bpm;
        baby->path[0].crying = baby->current_crying;

        baby->current_state = PATHFINDING;
    }
}

// --Function for updating if it is the correct cell--
void correct_cell(struct controller *baby) {

    baby->depth++;
    baby->path[baby->depth].position = baby->command;

    // Changes the associated bpm and crying of the path depth to the current one as a reference for when we do backtracking from K9 in case of panic
    baby->path[baby->depth].bpm = baby->current_bpm;
    baby->path[baby->depth].crying = baby->current_crying;

    if (baby->depth > baby->knownDepth) {
        baby->knownDepth = baby->depth;
    }

    baby->freq_tried = false;
    baby->amp_tried = false;
}

void return_previous_step(struct controller *baby) {
    bool stable = is_stable(baby);

    float bpm_difference = fabsf(baby->current_bpm - baby->path[baby->depth].bpm);
    float crying_difference = fabsf(baby->current_crying - baby->path[baby->depth].crying);

    if (baby->last_rocking_change_time >= MIN_RESPONSE && stable) {
        if (bpm_difference < BPM_MATCH_THRESHOLD && crying_difference < CRY_MATCH_THRESHOLD) {
            baby->current_state = PATHFINDING;
            return;
        }

        if (is_panic(baby)) {
            start_panic_recovery(baby);
            return;
        }
    }

    if (baby->last_rocking_change_time >= MAX_OBSERVATION) {
        baby->current_state = FAULT;
    }
}

// --Function for updating if the cell is incorrect--
void incorrect_cell(struct controller *baby) {
    baby->command = baby->path[baby->depth].position;

    if (SendMotorCommand(baby->command.frequency, baby->command.amplitude)) {
        resetObservation(baby); // Reset stability reference values to current values

        baby->current_state = RETURN_PREVIOUS_STEP;
    } else {
        baby->current_state = FAULT;
    }
}

// --Function for checking if stress is stable--
bool is_stable(struct controller *baby) {
    if (!baby->heartbeat_available || !baby->crying_available) {
        return false;
    }

    // Make sure we have received new measurements from both subgroups
    if (baby->last_heartbeat_update == baby->stability_heartbeat_update ||
        baby->last_crying_update == baby->stability_crying_update) {
        return false;
    }

    baby->stability_heartbeat_update = baby->last_heartbeat_update;
    baby->stability_crying_update = baby->last_crying_update;

    float bpm_difference = fabsf(baby->current_bpm - baby->stability_reference_bpm);
    float crying_difference = fabsf(baby->current_crying - baby->stability_reference_crying);
    uint64_t current_time = getTimeMilliseconds();

    if (baby->stability_start_time == 0 || bpm_difference >= BPM_STABILITY_THRESHOLD || crying_difference >= CRY_STABILITY_THRESHOLD) {
        updateStabilityReference(baby);
        baby->stability_start_time = current_time;
        baby->time_since_stability = 0;
        return false;
    }

    baby->time_since_stability = current_time - baby->stability_start_time;

    return baby->time_since_stability >= STABILITY_TIME;
}

// --Function to check that heartbeat and crying describe the same stress level--
bool sensors_agree(struct controller *baby) {
    float heartStress = stressfromHeartbeat(baby->current_bpm);
    float cryStress = stressfromCrying(baby->current_crying);

    if (!isfinite(cryStress)) { // Crying is at its maximum, so stress is about 48% or higher
        return heartStress >= 48.0f - AGREE_THRESHOLD;
    }

    return fabsf(heartStress - cryStress) <= AGREE_THRESHOLD;
}

bool is_panic(struct controller *baby) {
    // This tells us the difference between our current stress values with those at K9 to determine if we're in a panic block or jump situation
    float bpm_difference = fabsf(baby->current_bpm - baby->path[0].bpm);
    float crying_difference = fabsf(baby->current_crying - baby->path[0].crying);

    if (bpm_difference < BPM_MATCH_THRESHOLD && crying_difference < CRY_MATCH_THRESHOLD && baby->depth != 0) {
        return true; // If the difference in either BPM or crying is less than the threshold, we are in a panic situation
    } else {
        return false; // If both differences are greater than the threshold, we are not in a panic situation since the values are not similar to those at K9
    }
}

void start_panic_recovery(struct controller *baby) {
    if (baby->recoveries >= MAX_RECOVERIES) {
        baby->current_state = FAULT;
        return;
    }

    baby->recoveries++;
    baby->command.frequency = baby->path[0].position.frequency; // Set command to the last known position in the matrix
    baby->command.amplitude = baby->path[0].position.amplitude;

    if (SendMotorCommand(baby->command.frequency, baby->command.amplitude)) {
        resetObservation(baby); // Reset stability reference values to current values
        baby->current_state = PANIC_RECOVERY;
    } else {
        baby->current_state = FAULT;
    }
}

void panic_recovery(struct controller *baby) {
    bool stable = is_stable(baby); // Check if the stress is stable before making any decisions
    int target_depth;
    int wait_time;

    if (baby->command.frequency == 5 && baby->command.amplitude == 5) {

        target_depth = 0;
        wait_time = PANIC_WAIT;

        if (target_depth < 0 || target_depth > baby->knownDepth || target_depth >= 9) {
            baby->current_state = FAULT;
            return;
        }

    } else {
        target_depth = baby->depth + 1;
        wait_time = MIN_RESPONSE;
    }

    if (baby->last_rocking_change_time < (uint64_t)wait_time) {
        return;
    }

    float bpm_difference = fabsf(baby->current_bpm - baby->path[target_depth].bpm);
    float crying_difference = fabsf(baby->current_crying - baby->path[target_depth].crying);

    if (stable && bpm_difference < BPM_MATCH_THRESHOLD &&
        crying_difference < CRY_MATCH_THRESHOLD) {
        // check that we have successfully reached the recorded cell
        baby->depth = target_depth;

        // Check whether we have recovered all our previous progress
        if (baby->depth == baby->knownDepth) {
            // FIX 5: the interrupted test proved nothing, so both directions are open again
            baby->freq_tried = false;
            baby->amp_tried = false;
            baby->current_state = PATHFINDING;
            return;
        }

        // Move to the next previously successful cell
        baby->command = baby->path[baby->depth + 1].position;

        if (SendMotorCommand(baby->command.frequency, baby->command.amplitude)) {
            resetObservation(baby);
        } else {
            baby->current_state = FAULT;
        }
    } else if (baby->last_rocking_change_time >= MAX_OBSERVATION) {
        start_panic_recovery(baby);
    }
}

bool is_calm(struct controller *baby) {
    return baby->heartbeat_available && baby->crying_available &&
           baby->current_bpm <= CALM_BPM + BPM_MATCH_THRESHOLD &&
           baby->current_crying <= CALM_CRY + CRY_MATCH_THRESHOLD;
}

void maintain(struct controller *baby) {
    if (!is_stable(baby)) {
        return;
    }

    if (is_panic(baby)) {
        start_panic_recovery(baby);
    } else if (!is_calm(baby)) {
        printf("ERROR: Baby is no longer calm.\n");
        baby->current_state = FAULT;
    }
}

void controller_state(struct controller *baby) {

    switch (baby->current_state) {
    case INITIALIZATION:
        initialization_observation(baby);
        break;
    case PATHFINDING:
        pathfinding(baby);
        break;
    case OBSERVATION:
        Observation(baby);
        break;
    case PANIC_RECOVERY:
        panic_recovery(baby);
        break;
    case RETURN_PREVIOUS_STEP:
        return_previous_step(baby);
        break;
    case MAINTAIN:
        maintain(baby);
        break;
    case FAULT:
        break;
    }
}

// ============================================================================
// PART 3: RUNNING THE DEMO
// ============================================================================

static bool next_pressed = false;    // BTN0
static bool disturb_pressed = false; // BTN1

// --Wait, and remember any button that is pushed in the meantime--
static void waitWithButtons(int milliseconds) {
    static int last_state[2] = {BUTTON_PUSHED, BUTTON_PUSHED}; // A button held since the last run does not count

    for (int waited = 0; waited < milliseconds; waited += 20) {
        sleep_msec(20);
        for (int i = 0; i < 2; i++) {
            int state = get_button_state(i);
            if (state == BUTTON_PUSHED && last_state[i] == BUTTON_NOT_PUSHED) {
                if (i == 0) next_pressed = true;
                else disturb_pressed = true;
            }
            last_state[i] = state;
        }
    }
}

// --First screen: show the examiners the matrix that the algorithm has to solve--
static void showHiddenMatrix(display_t *lcd, int matrix) {
    char text[24];
    display_init(lcd);
    displayFillScreen(lcd, RYB_INK);

    displayDrawFillRect(lcd, 0, 0, 239, 27, RYB_AMBER);
    lcdText(lcd, 37, 7, 2, "SIMULATED BABY", RYB_INK);
    snprintf(text, sizeof text, "MATRIX %d OF %d", matrix + 1, NUM_MATRICES);
    lcdText(lcd, 43, 36, 2, text, RYB_PAPER);

    for (int i = 0; i < 5; i++) {
        snprintf(text, sizeof text, "F%d", (i + 1) % 10);
        lcdText(lcd, 59 + 33 * i, 60, 2, text, RYB_LABEL);
        snprintf(text, sizeof text, "A%d", (i + 1) % 10);
        lcdText(lcd, 25, 81 + 22 * i, 2, text, RYB_LABEL);

        for (int f = 0; f < 5; f++) {
            int level = matrices[matrix][i][f];
            int x = 55 + 33 * f;
            int y = 78 + 22 * i;
            displayDrawFillRect(lcd, x, y, x + 29, y + 18, stress_colour[level - 1]);
            snprintf(text, sizeof text, "K%d", level % 10);
            lcdText(lcd, x + 4, y + 3, 2, text, RYB_INK);
        }
    }

    lcdText(lcd, 43, 197, 2, "THE ALGORITHM", RYB_LABEL);
    lcdText(lcd, 31, 217, 2, "CANNOT SEE THIS", RYB_LABEL);

    for (int i = 0; i < 40 && !next_pressed; i++) waitWithButtons(200); // 8 seconds, or until BTN0
    next_pressed = false;
    display_destroy(lcd); // startDisplay() opens the screen again
}

int main(int argc, char *argv[]) {
    int matrix = argc > 1 ? atoi(argv[1]) - 1 : 0; // ./main 2 starts with matrix 2
    if (matrix < 0 || matrix >= NUM_MATRICES) matrix = 0;

    pynq_init();
    buttons_init();

    display_t lcd;
    showHiddenMatrix(&lcd, matrix);

    startDisplay(&lcd);
    displayDrawFillRect(&lcd, 181, 138, 238, 151, RYB_INK);
    lcdText(&lcd, 181, 138, 2, "SIM", RYB_AMBER); // Never mistake this for a real measurement

    struct controller baby = {0};
    printf("RESCUE DEMO, matrix %d of %d. BTN0: next matrix, BTN1: disturb the baby.\n", matrix + 1, NUM_MATRICES);
    startBaby(matrix);
    updateCommunication(&baby);
    updateValues(&baby);
    initialization_FA(&baby);

    enum state last_state = INITIALIZATION;

    while (!next_pressed) {
        if (baby.current_state != FAULT) {
            if (disturb_pressed) {
                simulateBaby();
                sim.stress = 100.0f;
                printf("Baby disturbed: stress jumps to 100%%\n");
            }
            disturb_pressed = false;

            // The same steps as in the real program
            updateCommunication(&baby);
            updateValues(&baby);
            baby.current_stress_level = determineStressLevel(&baby);
            baby.last_rocking_change_time = getTimeMilliseconds() - baby.rocking_change_timestamp;
            controller_state(&baby);
            updateDisplay(&lcd, &baby);

            if (baby.current_state != last_state) {
                last_state = baby.current_state;
                if (last_state == MAINTAIN) printf("Baby is calm at F1 A1.\n");
                if (last_state == PANIC_RECOVERY) printf("Panic detected, going back along the known path.\n");
                if (last_state == FAULT) printf("FAULT: Decision making stopped. Press BTN0 for the next matrix.\n");
            }
        }

        waitWithButtons(SAMPLE_INTERVAL / DEMO_SPEED);
    }

    // BTN0: start this program again with the next matrix
    char next_matrix[] = {(char)('1' + (matrix + 1) % NUM_MATRICES), '\0'};
    char *arguments[] = {argv[0], next_matrix, NULL};
    fflush(stdout);
    display_destroy(&lcd);
    buttons_destroy();
    pynq_destroy();
    execv("/proc/self/exe", arguments);

    perror("execv"); // Only reached when restarting failed
    return EXIT_FAILURE;
}
