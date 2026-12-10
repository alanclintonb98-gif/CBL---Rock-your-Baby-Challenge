#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>
#include <libpynq.h>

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
#define CRY_CHANGE_THRESHOLD 5.0f    // A minimum threshold for us to consider a change in stress level for change in crying level
#define BPM_STABILITY_THRESHOLD 1.0f
#define STABILITY_TIME 2000
#define CRY_STABILITY_THRESHOLD 2.0f

struct position
{
    int frequency; // We are defining a structure with following characterisations instead of having to make new variables for each
    int amplitude;
};

struct pathstep
{                             // Structure allows us to create of type struct pathstep which contains the BPM and crying level as well as the coodinates which are accessed from another structure (Position)
    struct position position; // We can access struct position's data
    float bpm;                // to record what values of measurements were present for a position in the matrix which helps us in attemping recovery in case of panic block or jump
    float crying;
};

/* we use enumerations here as a way to keep track of what task we are doing as of now instead of using int state for values that correspond to different tasks (this does the same without us having to do it manually)*/

enum state
{

    INITIALIZATION, // records state for getting values in the beginning from other sub groups at F5 and A5
    PATHFINDING,
    OBSERVATION,          // state for any point where we're observing if change has led to change or not to help us make our decision through the matrix
    PANIC_RECOVERY,       // If we've got panic block or jump and back at K9 and are recovering back to the last position in the matrix
    RETURN_PREVIOUS_STEP, // This state is to return back if change either by F-1 or A-1 leads to no change or worse stress, then we return back to the last position and try the other neighbouring position in the matrix (only positions considered are up and down)
    MAINTAIN,             // State to maintain if we've reached K1 with F1 and A1
    FAULT                 // If something goes wrong in the algorithm and it continuosly doesn't work, instead of having an infinite loop of failed attempts, we can do something else.
};

struct controller
{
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
};

// --Function to calculate derivative at two points in time (current and previous) for both BPM and crying to see how much the stress is changing--
float calculateDerivative(float current_value, float previous_value)
{
    float derivative = (current_value - previous_value) / (SAMPLE_INTERVAL / 1000.0f); // Simple calculation of derivative using difference in values and the time being the sample interval rate (in seconds)
    return derivative;
}

// --This is a simple function to check if the stress has changed over our waiting period (MIN_RESPOND) and it does it using the baseline values of the previous time and teh current values.--
bool is_stress_decreasing(struct controller *baby)
{

    float bpm_decrease = baby->baseline_bpm - baby->current_bpm;
    float crying_decrease = baby->baseline_crying - baby->current_crying;
}

// --Function for calculating stress based on heartbeat sensor--
float stressfromHeartbeat(float bpm)
{
    float stress_heartbeat = (bpm - 40.0f) / 2.0f;
    return stress_heartbeat;
}

// --Function for calculating stress based on crying sensor--
float stressfromCrying(float crying)
{
    if (crying >= 100.0f)
    {
        return NAN;
    }

    float stress_crying = (crying + 12.5f) / 2.25f;
    return stress_crying;
}

// --Function for sending command to the motors--
bool SendMotorCommand(int frequency, int amplitude)
{
    if ((frequency < 1 || frequency > 5) || (amplitude < 1 || amplitude > 5))
    {
        return false;
    }
    else
    {
        printf("Motor command: F%d A%d", frequency, amplitude); // placeholder for actual communication protocol
        return true;
    }
}
// --Function for updating current baby BPM and crying level--
void updateValues(struct controller *baby, float bpm, float crying)
{
    baby->current_bpm = 75;    // Values should be in percent
    baby->current_crying = 75; // Placeholder values, should be read from communication protocol
}

// --Function to determine baby stress level--
int determineStressLevel(float current_bpm, float current_crying)
{

    float heartbeatstress = stressfromHeartbeat(current_bpm);
    float cryingstress = stressfromCrying(current_crying);

    if (current_crying >= 95.0f)
    {
        return heartbeatstress;
    }
    else
    {
        float totalstress = 0.2f * heartbeatstress + 0.8f * cryingstress; // sort of arbitrary values for now before actual testing and calibrating parameter values
        return totalstress;
    }
}

// --Function for updating baby stress reference values--
void updateStabilityReference(struct controller *baby)
{
    baby->stability_reference_bpm = baby->current_bpm;
    baby->stability_reference_crying = baby->current_crying;
}

float stressDerivative(float current_bpm, float last_bpm, float current_crying, float last_crying, float time_difference)
{
    // for this function, you need the current and last measurements of crying and heartbeat, and the time between the samples.
    int stress_change_heartbeat;
    int stress_change_crying;
    int stress_change;
    stress_change_heartbeat = (current_bpm - last_bpm) / time_difference;
    stress_change_crying = (current_crying - last_crying) / time_difference;
    // when the stress is k1-k5, the stress change of crying is twice as big as the stress change of heartbeat. at k6-k9, crying doesnt change.
    if (stress_change_crying < stress_change_heartbeat)
    {
        stress_change = stress_change_heartbeat;
    }
    else
    {
        stress_change = (stress_change_crying / 2 + stress_change_heartbeat) / 2;
    }
    return stress_change;
}

// --Function for finding path through the matrix--
void pathfinding(struct controller *baby)
{

    bool check = new_cell(baby); // Program for decisions for testing next neighbouring cell

    if (check == true)
    {

        baby->baseline_bpm = baby->current_bpm;
        baby->baseline_crying = baby->current_crying;

        SendMotorCommand(baby->command.frequency, baby->command.amplitude);

        if (SendMotorCommand(baby->command.frequency, baby->command.amplitude))
        {
            baby->last_rocking_change_time = 0;
            baby->time time_since_stability = 0;

            baby->current_state = OBSERVATION;
        }
        else
        {
            baby->current_state = FAULT;
        }
    }
    else
    {
        int frequency = baby->path[baby->depth].position.frequency;
        int amplitude = baby->path[baby->depth].position.amplitude;

        if (frequency == 1 && amplitude == 1)
        {
            baby->current_state = MAINTAIN;
        }
        else
        {
            baby->current_state = FAULT;
        }
    }

    // Next program is to check if our change was successful or not
    // This is wrong so I'm making it a comment for reference:
    // correct_cell (baby);
    // (it executes the correct command regardless)
}

// --Function for checking if new cell has changed--
bool new_cell(struct controller *baby)
{

    int frequency = baby->path[baby->depth].position.frequency;
    int amplitude = baby->path[baby->depth].position.amplitude;

    if (frequency > 1 && baby->freq_tried == false)
    {
        baby->command.frequency = frequency - 1;
        baby->command.amplitude = amplitude;

        baby->freq_tried = true;
        return true;
    }
    else if (amplitude > 1 && baby->amp_tried == false)
    {
        baby->command.amplitude = amplitude - 1;
        baby->command.frequency = frequency;

        baby->amp_tried = true;
        return true;
    }
    else
    {
        return false;
    }
}

// --Function for initializing frequency and amplitude of motors--
void initialization_FA(struct controller *baby)
{
    baby->path[0].position.frequency = 5;
    baby->path[0].position.amplitude = 5;

    baby->command = baby->path[0].position;

    baby->current_state = INITIALIZATION;
}

// --Function for updating if it is the correct cell--
void correct_cell(struct controller *baby)
{

    baby->depth++;
    baby->path[baby->depth].position = baby->command;

    // Changes the associated bpm and crying of the path depth to the current one as a reference for when we do backtracking from K9 in case of panic
    baby->path[baby->depth].bpm = baby->current_bpm;
    baby->path[baby->depth].crying = baby->current_crying;

    if (baby->depth > baby->knownDepth)
    {
        baby->knownDepth = baby->depth;
    }

    baby->freq_tried = false;
    baby->amp_tried = false;
}

// --Function for updating if the cell is incorrect--
void incorrect_cell(struct controller *baby)
{
    baby->command = baby->path[baby->depth].position;

    if (SendMotorCommand(baby->command.frequency,
                         baby->command.amplitude))
    {

        baby->current_state = RETURN_PREVIOUS_STEP;
    }
    else
    {
        baby->current_state = FAULT;
    }
}

// --Function for checking if stress is stable--
bool is_stable(struct controller *baby)
{
    float bpm_difference = fabsf(baby->current_bpm - baby->stability_reference_bpm);
    float crying_difference = fabsf(baby->current_crying - baby->stability_reference_crying);

    if (bpm_difference >= BPM_STABILITY_THRESHOLD || crying_difference >= CRY_STABILITY_THRESHOLD)
    {
        baby->stability_reference_bpm = baby->current_bpm;
        baby->stability_reference_crying = baby->current_crying;
        baby->time_since_stability = 0; // Reset the stability timer
        return false;                   // Not stable
    }

    return true; // Stable otherwise
}

// --Function to compare stress levels between previous and new cells--
bool compareStressLevels(float current_stress_level, float previous_stress_level)
{
    // the inputs needed are the stress level from the previous matrix position and the current stress level (make sure there's enough time in between!!)
    // the function will return true if the stress level has decreased
    if (current_stress_level < previous_stress_level)
    {
        return true;
    }
    else
    {
        return false;
    }
}

// --*MAIN FUNCTION*--
int main(void)
{

    pynq_init(); // to start PYNQ hardware
    /*
    -----------LIST OF CURRENT FUNCTIONS & VARIABLES---------------------
    FUNCTIONS

    float stressfromHeartbeat(float bpm)                        // NOT IMPLEMENTED IN SKELETON YET heartbeat in bpm -> stress percentage
    float stressfromCrying(float crying)                        // NOT IMPLEMENTED IN SKELETON YET crying volume(?) -> stress percentge, if stress is 50-100, it returns NAN
    bool SendMotorCommand(int frequency, int amplitude)         // NOT IMPLEMENTED IN SKELETON YET if next matrix position exists, it prints it. else, it returns false.
    void updateValues(struct controller *baby, float bpm, float crying) // NOT IMPLEMENTED IN SKELETON YET
    int determineStressLevel(float current_bpm, float current_crying)   // NOT IMPLEMENTED IN SKELETON YET
    void updateStabilityReference (struct controller *baby)             // NOT IMPLEMENTED IN SKELETON YET stress levels of the baby at the previous (verified correct) matrix position
    float stressDerivative(float current_bpm, float last_bpm, float current_crying, float last_crying, float time_difference)   // NOT IMPLEMENTED IN SKELETON YET how fast the stress is changing (negative output if its going down)
    void pathfinding(struct controller *baby)                   // NOT IMPLEMENTED IN SKELETON YET the algorithm for one step
    bool new_cell (struct controller *baby)                     // NOT IMPLEMENTED IN SKELETON YET
    void initialization_FA (struct controller *baby)            // NOT IMPLEMENTED IN SKELETON YET
    void correct_cell (struct controller *baby)
    void incorrect_cell (struct controller *baby)
    bool is_stable (struct controller *baby)
    bool compareStressLevels(float current_stress_level, float previous_stress_level)
    float calculateDerivative(float current_value, float previous_value) // calculates derivative of bpm and stress level based on current and previous values and time difference

    VARIABLES
    SAMPLE_INTERVAL             // NOT IMPLEMENTED IN SKELETON YET in ms
    MIN_RESPONSE                // NOT IMPLEMENTED IN SKELETON YET wait time before making a decision
    MAX_OBSERVATION             // NOT IMPLEMENTED IN SKELETON YET max wait time before making a decision
    NO_CHANGE_WAIT              // NOT IMPLEMENTED IN SKELETON YET wait time before concludinging stress level is stable
    STABILITY_TIME              // NOT IMPLEMENTED IN SKELETON YET wait time before concluding measurements are stable
    PANIC_WAIT                  // NOT IMPLEMENTED IN SKELETON YET time delay for waiting under panic block
    MAX_RECOVERIES              // NOT IMPLEMENTED IN SKELETON YET max number of recovery attempts (resets after panic jump)
    BPM_CHANGE_THRESHOLD        // NOT IMPLEMENTED IN SKELETON YET threshold for stress level change heartbeat
    BPM_STABILITY_THRESHOLD     // NOT IMPLEMENTED IN SKELETON YET until this threshold bpm is stable
    BPM_MATCH_THRESHOLD         // NOT IMPLEMENTED IN SKELETON YET if the baby is at a different stress level than last attempt at the same position, but within the threshold range, it will match last time's stress level
    CRY_CHANGE_THRESHOLD        // NOT IMPLEMENTED IN SKELETON YET threshold for stress level change crying




    */

    /*
    -------------------SKELETON MAIN-------------------------------------
    int main(void){
        initiate;                                                                           //what are all the things that need initiation?
        do{
            determine_next_position;                                                        //find function name and necessary inputs
            if(next_position == up){                                                        //find variable names
                go_up;                                                                      //find function name and necessary inputs
            }
            elseif(next_position == left){                                                  //find variable names
                go_left;                                                                    //find function name and necessary inputs
            }
            wait(MIN_RESPONSE);                                                             //find function name and necessary inputs
            evaluate_stress_level;                                                          //find function name and necessary inputs
            if (stress level >= last stress level && recovery attempts < MAX_RECOVERIES){   //find variable names
                if(last_direction == up){                                                   //find variable names
                    go_down;                                                                //find function name and necessary inputs
                }
                elseif(last_direction == left){                                             //find variable names
                    go_right;                                                               //find function name and necessary inputs
                }
                mark_direction_as_wrong;                                                    //find function name and necessary inputs
                wait(NO_CHANGE_WAIT);                                                       //find function name and necessary inputs
                evaluate_stress_derivative;                                                 //find function name and necessary inputs
                if(stress_derivative == stable){                                            //find variable name
                    restart_at_A5F5;                                                        //find function name and necessary inputs
                    wait(PANIC_WAIT);                                                       //find function name and necessary inputs
                }
            }
            evaluate_stress_derivative;                                                     //find function name and necessary inputs
            if(stress_derivative != stable){                                                //find variable names
                do{
                    wait_minimum_wait_time;                                                 //find function name and necessary inputs
                    evaluate_stress_derivative;                                             //find function name and necessary inputs
                } while(stress_derivative != stable && wait_time < max_wait_time);          //find variable names
            }
        } while(position != A1F1);                                                          //find variable names
    }*/
    struct controller baby = {0}; // Initialising variable baby and the characteristic variables of the structures to 0.
    baby.depth = 0;
    baby.knownDepth = 0;

    baby.current_stress_level = determineStressLevel(baby.current_bpm, baby.current_crying);

    pathfinding{&baby};
}
