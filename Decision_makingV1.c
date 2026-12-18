#define _POSIX_C_SOURCE 200809L
#include <libpynq.h>
#include <math.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>

// time related stuff

#include <signal.h>
#include <string.h>
#include <sys/select.h>
#include <time.h>
#include <unistd.h>

#define STARTUP_TIMEOUT 15000
#define MAX_BLIND_WAIT 6000
#define MOTOR_REFRESH 800
#define CALM_BPM 64.0f
#define CALM_CRY 16.0f

// -- COMMUNICATION PROTOCOL PARAMETERS --

#define HEARTBEAT_ADDRESS 0x42
#define CRYING_ADDRESS 0x43
#define MOTOR_ADDRESS 0x44

#define DATA_REGISTER 0
#define ACK_REGISTER 1

#define HEARTBEAT_TIMEOUT 3000
#define CRYING_TIMEOUT 3000

#define MOTOR_TIMEOUT 1000
#define MAX_MOTOR_RETRIES 3

#define SDA_PIN IO_AR0
#define SCL_PIN IO_AR1

/* Details for this program - Version 1:

- We want to automatically find a pathway without knowing the K values of the matrix
- This skeleton program does not incorporate the communication protocol part of the project
- We set the different values for crying and heartbeat to internally check the working of our decision making logic.
- Program uses derivatives rather than only relying on the stress function value to make faster analyses of which pathway to choose.
- We also incorporate memory of past successful movements to be able to backtrack back to a point in case of panic block or panic jump.

Todo:

- Implement communication protocol into data for reciving and transmitting data (Alan)
- Stress analysis
    -DONE- implement function for updating variable values for the incoming values recieved from heartbeat and crying (Arsenijs)
    -DONE- implement function to determine stress level (Thera)
    -DONE- implement function for checking if stress is stable (Arsenijs)
    -DONE- implement function for using derivative to calculate how much the stress is decreasing (Thera)
    -DONE- implement function for stability reference (which updates automatically depending on how the stress function goes) (Arsenijs)
    -DONE- implement function that compares current stress level to stress level of previous matrix position (Thera)
    - Communication protocol (Alan)
    - Timing system to be implemented
    - PYNQ display
    -
- Pathfinding and Actual Decision making
    - implement function for next decision to be carried out (Alan)
    -DONE- record previously attempted decisions that were successful (for backlog) (Arsenijs)
    -DONE- Implement panic recovery (essentially just coming back to previous cell after panic using the backlog) (Thera)
    -
    -


*/

// Below are the parameters to test on the baby (which is to be changed accordingly) to match with how the baby system works.

#define SAMPLE_INTERVAL 200   // time interval between samples in ms
#define MIN_RESPONSE 2000     // minimum wait time before evaluating a response
#define NO_CHANGE_WAIT 8000   // Minimum time delay required before concluding no change occured stress level in the system.
#define STABILITY_TIME 2000   // Time delay until we can definitively say measurements are stable
#define MAX_OBSERVATION 25000 // Max response time delay for making a decision (if system is not stable before that, we're doing something wrong)
#define PANIC_WAIT 10000      // Time delay for waiting under panic block
#define MAX_RECOVERIES 3      // Maximum number of panic recovery attempts (to avoid us from being in an infinite loop if we fail to find the correct pathway)

#define BPM_CHANGE_THRESHOLD 2.0f    // A minimum threshold for us to consider a change in stress level
#define BPM_STABILITY_THRESHOLD 1.0f // The maximum tolerated variation from our stability reference for us to consider the measurements still stable
#define BPM_MATCH_THRESHOLD 3.0f     // Tolerance for matching previously recorded BPM values when attemping recovery from panic block or jump from K9
#define CRY_MATCH_THRESHOLD 5.0f     // same as the bpm one but for crying level
#define CRY_CHANGE_THRESHOLD 5.0f    // A minimum threshold for us to consider a change in stress level for change in crying level
#define CRY_STABILITY_THRESHOLD 2.0f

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

    uint32_t last_rocking_change_time; // stores how long it's been since we changed F or A so that we can compare with MIN_RESPONSE and
    uint32_t time_since_stability;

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
    uint64_t last_rocking_change_time;
    uint64_t time_since_stability;

    uint64_t rocking_change_timestamp;
    uint64_t stability_start_time;

    uint64_t stability_heartbeat_update;
    uint64_t stability_crying_update;
};

// File header for display stuff

#include "ryb_display.h"




// Forward declarations for functions that are called earlier so that we dont have to rearrange the order of the functions

void updateStabilityReference(struct controller *baby);
bool is_stable(struct controller *baby);
bool is_calm(struct controller *baby);
bool is_panic(struct controller *baby);
bool new_cell(struct controller *baby);
void correct_cell(struct controller *baby);
void incorrect_cell(struct controller *baby);
void start_panic_recovery(struct controller *baby);

// -- TIMING FUNCTION --

uint64_t getTimeMilliseconds(void) {
    struct timespec current_time;

    if (clock_gettime(CLOCK_MONOTONIC, &current_time) != 0) {
        perror("clock_gettime");
        exit(EXIT_FAILURE);
    }

    uint64_t milliseconds =
        (uint64_t)current_time.tv_sec * 1000 +
        (uint64_t)current_time.tv_nsec / 1000000;

    return milliseconds;
}

// -- INITIALISE I2C COMMUNICATION --

bool initialiseCommunication(void) {
    // Temporarily configure the pins as inputs
    switchbox_set_pin(SDA_PIN, SWB_GPIO);
    switchbox_set_pin(SCL_PIN, SWB_GPIO);

    gpio_set_direction(SDA_PIN, GPIO_DIR_INPUT);
    gpio_set_direction(SCL_PIN, GPIO_DIR_INPUT);

    sleep_msec(10);

    // Check whether the I2C bus is idle
    if (gpio_get_level(SDA_PIN) != GPIO_LEVEL_HIGH ||
        gpio_get_level(SCL_PIN) != GPIO_LEVEL_HIGH) {
        printf("ERROR: I2C bus is not idle.\n");
        return false;
    }

    // Initialise and reset the I2C peripheral
    iic_init(IIC0);
    iic_reset(IIC0);

    // Connect the physical pins to the I2C peripheral
    switchbox_set_pin(SDA_PIN, SWB_IIC0_SDA);
    switchbox_set_pin(SCL_PIN, SWB_IIC0_SCL);

    printf("I2C communication initialised successfully.\n");

    return true;
}

// -- READ A 32-BIT REGISTER FROM A SLAVE --

bool readRegister(uint8_t address, uint8_t reg, uint32_t *value) {
    uint8_t data[4] = {0};

    if (iic_read_register(IIC0, address, reg, data, 4) != 0) {
        return false;
    }

    *value = (uint32_t)data[0] | ((uint32_t)data[1] << 8) | ((uint32_t)data[2] << 16) | ((uint32_t)data[3] << 24);

    return true;
}

// -- WRITE A 32-BIT REGISTER TO A SLAVE --

bool writeRegister(uint8_t address, uint8_t reg, uint32_t value) {
    uint8_t data[4];

    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
    data[2] = (uint8_t)(value >> 16);
    data[3] = (uint8_t)(value >> 24);

    if (iic_write_register(IIC0, address, reg, data, 4) != 0) {
        return false;
    }

    return true;
}

// -- RECEIVE HEARTBEAT MEASUREMENTS --

void receiveHeartbeat(struct controller *baby) {
    uint32_t received_data;

    baby->new_heartbeat = false;

    if (readRegister(HEARTBEAT_ADDRESS, DATA_REGISTER, &received_data)) {
        uint16_t sequence = received_data >> 16;
        uint16_t bpm = received_data & 0xFFFF;

        // Establish the initial sequence number
        if (!baby->heartbeat_seen) {
            baby->last_heartbeat_sequence = sequence;
            baby->heartbeat_seen = true;
        }

        // Check whether a new measurement has arrived
        else if (sequence != baby->last_heartbeat_sequence) {
            baby->last_heartbeat_sequence = sequence;

            // Check whether the measurement is valid
            if (sequence != 0 && bpm >= 60 && bpm <= 240) {
                uint64_t current_time = getTimeMilliseconds();

                if (baby->heartbeat_available &&
                    current_time - baby->last_heartbeat_update < HEARTBEAT_TIMEOUT) {
                    baby->heartbeat_time_difference =
                        (current_time - baby->last_heartbeat_update) / 1000.0f;
                } else {
                    baby->heartbeat_time_difference = 0.0f;
                }

                baby->previous_bpm = baby->current_bpm;
                baby->current_bpm = (float)bpm;

                baby->last_heartbeat_update = current_time;

                baby->heartbeat_available = true;
                baby->new_heartbeat = true;
            } else {
                baby->heartbeat_available = false;
            }
        }
    }

    // Check whether the last measurement has expired
    if (baby->heartbeat_available &&
        getTimeMilliseconds() - baby->last_heartbeat_update >= HEARTBEAT_TIMEOUT) {
        baby->heartbeat_available = false;

        printf("WARNING: Heartbeat measurement unavailable.\n");
    }
}

// -- RECEIVE CRYING MEASUREMENTS --

void receiveCrying(struct controller *baby) {
    uint32_t received_data;

    baby->new_crying = false;

    if (readRegister(CRYING_ADDRESS, DATA_REGISTER, &received_data)) {
        uint16_t sequence = received_data >> 16;
        uint16_t crying_raw = received_data & 0xFFFF;

        // Establish the initial sequence number
        if (!baby->crying_seen) {
            baby->last_crying_sequence = sequence;
            baby->crying_seen = true;
        }

        // Check whether a new measurement has arrived
        else if (sequence != baby->last_crying_sequence) {
            baby->last_crying_sequence = sequence;

            // Check whether the measurement is valid
            if (sequence != 0 && crying_raw <= 10000) {
                uint64_t current_time = getTimeMilliseconds();

                // Calculate the time between consecutive valid measurements
                if (baby->crying_available &&
                    current_time - baby->last_crying_update < CRYING_TIMEOUT) {
                    baby->crying_time_difference =
                        (current_time - baby->last_crying_update) / 1000.0f;
                } else {
                    // First measurement or recovery after communication failure
                    baby->crying_time_difference = 0.0f;
                }

                // Update previous and current crying measurements
                baby->previous_crying = baby->current_crying;
                baby->current_crying = crying_raw / 100.0f;

                // Update timestamp and communication status
                baby->last_crying_update = current_time;

                baby->crying_available = true;
                baby->new_crying = true;
            } else {
                baby->crying_available = false;
            }
        }
    }

    // Check whether the last measurement has expired
    if (baby->crying_available &&
        getTimeMilliseconds() - baby->last_crying_update >= CRYING_TIMEOUT) {
        baby->crying_available = false;

        printf("WARNING: Crying measurement unavailable.\n");
    }
}

// -- UPDATE SENSOR COMMUNICATION --

void updateCommunication(struct controller *baby) {
    receiveHeartbeat(baby);
    receiveCrying(baby);
}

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

// --Function for sending command to the motors--
bool SendMotorCommand(int frequency, int amplitude) {
    static uint16_t command_sequence = 0;
    static bool sequence_initialised = false;

    uint32_t acknowledgement;

    // Check whether the requested regions are valid
    if (frequency < 1 || frequency > 5 ||
        amplitude < 1 || amplitude > 5) {
        printf("ERROR: Invalid motor command.\n");
        return false;
    }

    // Avoid reusing the motor's previous acknowledgement
    if (!sequence_initialised) {
        if (!readRegister(MOTOR_ADDRESS,
                          ACK_REGISTER,
                          &acknowledgement)) {
            printf("ERROR: Motor PYNQ unavailable.\n");
            return false;
        }

        command_sequence = acknowledgement >> 16;
        sequence_initialised = true;
    }

    command_sequence++;

    // Reserve sequence number 0 for initialisation
    if (command_sequence == 0) {
        command_sequence = 1;
    }

    // Combine all information into a single register
    uint32_t command =
        ((uint32_t)command_sequence << 16) |
        ((uint32_t)amplitude << 8) |
        (uint32_t)frequency;

    // Attempt to transmit the motor command
    for (int attempt = 0;
         attempt < MAX_MOTOR_RETRIES;
         attempt++) {
        if (writeRegister(MOTOR_ADDRESS,
                          DATA_REGISTER,
                          command)) {
            uint64_t start_time = getTimeMilliseconds();

            // Wait for acknowledgement
            while (getTimeMilliseconds() - start_time < MOTOR_TIMEOUT) {
                sleep_msec(20);

                if (readRegister(MOTOR_ADDRESS,
                                 ACK_REGISTER,
                                 &acknowledgement)) {
                    if (acknowledgement == command) {
                        printf("Motor command confirmed: F%d A%d\n",
                               frequency, amplitude);

                        return true;
                    }
                }
            }
        }

        printf("Motor communication attempt %d failed.\n",
               attempt + 1);

        sleep_msec(50);
    }

    printf("ERROR: Motor communication failed.\n");

    return false;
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

float stressDerivative(float current_bpm, float last_bpm, float current_crying, float last_crying, float time_difference) {
    // for this function, you need the current and last measurements of crying and heartbeat, and the time between the samples.
    int stress_change_heartbeat;
    int stress_change_crying;
    int stress_change;
    stress_change_heartbeat = (current_bpm - last_bpm) / time_difference;
    stress_change_crying = (current_crying - last_crying) / time_difference;
    // when the stress is k1-k5, the stress change of crying is twice as big as the stress change of heartbeat. at k6-k9, crying doesnt change.
    if (stress_change_crying < stress_change_heartbeat) {
        stress_change = stress_change_heartbeat;
    } else {
        stress_change = (stress_change_crying / 2 + stress_change_heartbeat) / 2;
    }
    return stress_change;
}

void Observation(struct controller *baby) {
    bool stable = is_stable(baby);

    if (baby->last_rocking_change_time < MIN_RESPONSE) {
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

// --Function to compare stress levels between previous and new cells--
bool compareStressLevels(float current_stress_level, float previous_stress_level) {
    // the inputs needed are the stress level from the previous matrix position and the current stress level (make sure there's enough time in between!!)
    // the function will return true if the stress level has decreased
    if (current_stress_level < previous_stress_level) {
        return true;
    } else {
        return false;
    }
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

// --*MAIN FUNCTION*--
int main(void) {
    pynq_init();
    struct controller baby = {0};

    if (!initialiseCommunication()) {
        pynq_destroy();
        return EXIT_FAILURE;
    }

    uint64_t startup_time = getTimeMilliseconds();

    // Wait until both measurement subgroups are available
    while (!baby.initialized && getTimeMilliseconds() - startup_time < STARTUP_TIMEOUT) {
        updateCommunication(&baby);
        updateValues(&baby);

        if (!baby.initialized) {
            sleep_msec(SAMPLE_INTERVAL);
        }
    }

    if (!baby.initialized) {
        printf("ERROR: Something isn't starting up\n");
        pynq_destroy();
        return EXIT_FAILURE;
    }

    display_t lcd;
    startDisplay(&lcd);

    initialization_FA(&baby);
    updateDisplay(&lcd, &baby);

    uint64_t missing_since = 0;

    // Main decision making loop
    while (baby.current_state != FAULT) {
        updateCommunication(&baby);
        updateValues(&baby);

        baby.current_stress_level = determineStressLevel(&baby);

        uint64_t current_time = getTimeMilliseconds();

        // Pause decision making if communication is lost
        if (!baby.initialized) {
            if (missing_since == 0) {
                missing_since = current_time;
                printf("Decision making paused because communication is lost.\n");
            }

            if (current_time - missing_since >= MAX_BLIND_WAIT) {
                printf("ERROR: Sensor communication lost.\n");
                baby.current_state = FAULT;
            }
        } else {
            // Check whether communication has been restored
            if (missing_since != 0) {
                missing_since = 0;
                resetObservation(&baby);

                if (baby.current_state == PATHFINDING) {
                    baby.current_state = RETURN_PREVIOUS_STEP;
                }

                printf("Sensor communication restored.\n");
            }

            baby.last_rocking_change_time = getTimeMilliseconds() - baby.rocking_change_timestamp;

            controller_state(&baby);
        }

        updateDisplay(&lcd, &baby);

        if (baby.current_state != FAULT) {
            sleep_msec(SAMPLE_INTERVAL);
        }
    }

    printf("FAULT: Decision making stopped.\n");

    display_destroy(&lcd);
    pynq_destroy();

    return EXIT_FAILURE;
}
