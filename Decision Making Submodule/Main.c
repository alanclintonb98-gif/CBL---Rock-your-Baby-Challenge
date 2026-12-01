#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <stdint.h>
#include <stdbool.h>


/* Details for this program - Version 1:

- We want to automatically find a pathway without knowing the K values of the matrix
- This skeleton program does not incorporate the communication protocol part of the project
- We set the different values for crying and heartbeat to internally check the working of our decision making logic.
- Program uses derivatives rather than only relying on the stress function value to make faster analyses of which pathway to choose.
- We also incorporate memory of past successful movements to be able to backtrack back to a point in case of panic block or panic jump.

Todo:

- Implement communication protocol into data for reciving and transmitting data (Alan)
- Stress analysis
    - implement function for updating variable values for the incoming values recieved from heartbeat and crying
    -DONE- implement function to determine stress level (Thera)
    -DONE- implement function for checking if stress is stable (Arsenijs)
    -DONE- implement function for using derivative to calculate how much the stress is decreasing (Thera)
    - implement function for stability reference (which updates automatically depending on how the stress function goes)
    -DONE- implement function that compares current stress level to stress level of previous matrix position (Thera)
- Pathfinding and Actual Decision making
    - implement function for next decision to be carried out (Alan)
    - record previously attempted decisions that were successful (for backlog) (Arsenijs)
    -DONE- Implement panic recovery (essentially just coming back to previous cell after panic using the backlog) (Thera)


*/

// Below are the parameters to test on the baby (which is to be changed accordingly) to match with how the baby system works.

#define SAMPLE_INTERVAL       200 // time interval between samples in ms
#define MIN_RESPONSE         2000 // minimum wait time before evaluating a response
#define NO_CHANGE_WAIT       8000 // Minimum time delay required before concluding no change occured stress level in the system.
#define STABILITY_TIME       2000 // Time delay until we can definitively say measurements are stable
#define MAX_OBSERVATION     25000 // Max response time delay for making a decision (if system is not stable before that, we're doing something wrong)
#define PANIC_WAIT          10000 // Time delay for waiting uder panic block
#define MAX_RECOVERIES             3 // Maximum number of panic recovery attempts (to avoid us from being in an infinite loop if we fail to find the correct pathway)

#define BPM_CHANGE_THRESHOLD     2.0f // A minimum threshold for us to consider a change in stress level
#define BPM_STABILITY_THRESHOLD  1.0f // The maximum tolerated variation from our stability reference for us to consider the measurements still stable
#define BPM_MATCH_THRESHOLD      3.0f // Tolerance for matching previously recorded BPM values when attemping recovery from panic block or jump from K9
#define CRY_CHANGE_THRESHOLD     5.0f // A minimum threshold for us to consider a change in stress level for change in crying level

struct position {
    int frequency; // We are defining a structure with following characterisations instead of having to make new variables for each
    int amplitude;

};

struct pathstep { // Structure allows us to create of type struct pathstep which contains the BPM and crying level as well as the coodinates which are accessed from another structure (Position)
    struct position position; // We can access struct position's data
    float bpm; // to record what values of measurements were present for a position in the matrix which helps us in attemping recovery in case of panic block or jump
    float crying;
};

/* we use enumerations here as a way to keep track of what task we are doing as of now instead of using int state for values that correspond to different tasks (this does the same without us having to do it manually)*/

enum state {

    INITIALIZATION, // records state for getting values in the beginning from other sub groups at F5 and A5
    OBSERVATION, // state for any point where we're observing if change has led to change or not to help us make our decision through the matrix
    PANIC_RECOVERY, // If we've got panic block or jump and back at K9 and are recovering back to the last position in the matrix
    RETURN_PREVIOUS_STEP, // This state is to return back if change either by F-1 or A-1 leads to no change or worse stress, then we return back to the last position and try the other neighbouring position in the matrix (only positions considered are up and down)
    MAINTAIN, // State to maintain if we've reached K1 with F1 and A1
    FAULT // If something goes wrong in the algorithm and it continuosly doesn't work, instead of having an infinite loop of failed attempts, we can do something else.

};


struct controller {
    struct pathstep path[9]; // allows us to create an array of type struct pathstep which contains the characteristic variables of pathstep and position
    int depth; // a characteristic variable for how far along the correct path we are currently on
    int knownDepth; // How far along the correct path have we previously discovered (for backlog purposes)

    struct position command; // we are storing a characteristic variable of type struct position (storing F and A) and this variable is for the next command (or decision) to calm the baby


    bool freq_tried; // purpose of these variables is to remember which direction we have already attempted in our current matrix position (up or left)
    bool amp_tried;

    int recoveries; // to keep track of how many times we are going into panic block or jump and attempting recovery (this works as a prevention in case our program fails to find a correct path and is in a constant loop which is killed by MAX_RECOVERIES = 3)

    float current_bpm; // These two variables hold the current BPM and crying level
    float current_crying;
    int current_stress_level;

    float baseline_bpm; // These two variables are recorded just before changing the rocking motion (F or A) to be able to compare this with the new values to check if it lead to a decrease or not
    float baseline_crying;

    float stability_reference_bpm; // These two variables are a stability reference to see if a change in F or A is still changing BPM and crying or if it has become stable (which would allow us to further evaluate what to do next)
    float stability_reference_crying; // unlike baseline variables, stability reference should update if the values were to deviate from the baseline

    /* uint is an integer data type same as int but stores only non negative numbers*/

    uint last_rocking_change_time; // stores how long it's been since we changed F or A so that we can compare with MIN_RESPONSE and
    uint time_since_stability;

    bool initialized; // To check if we have recieved a first sample of measurements from the heartbeat and crying subgroup

    enum state current_state;



};

void SendMotorCommand(int frequency, int amplitude) {
    if ((frequency < 1 || frequency > 5) || (amplitude < 1 || amplitude > 5)) {
        return false;
    } else {
        printf("Motor command: F%d A%d", frequency, amplitude); // placeholder for actual communication protocol
    }
}




int determineStressLevel(float current_bpm, float current_crying){
    //the input values current_bpm and current_crying have to be percentages
    //the stress level of the heartbeat is 10%-20% at k1, 20%-30% at k2 etc.
    // the stress level of crying is 0%-20% at k1, 20%-40% at k2 etc. and from k6 on it is at 100%. since the crying submodule probably won't give exactly 100%, there's a 10% buffer (I programmed k6+ as though it is 90%-100% crying volume).
    int stressLevel;
    if (current_bpm >= 10 && current_bpm < 20 && current_crying >= 0 && current_crying < 20){
        stressLevel = 1;
    }
    if (current_bpm >= 20 && current_bpm < 30 && current_crying >= 20 && current_crying < 40){
        stressLevel = 2;
    }
    if (current_bpm >= 30 && current_bpm < 40 && current_crying >= 40 && current_crying < 60){
        stressLevel = 3;
    }
    if (current_bpm >= 40 && current_bpm < 50 && current_crying >= 60 && current_crying < 80){
        stressLevel = 4;
    }
    if (current_bpm >= 50 && current_bpm < 60 && current_crying >= 80 && current_crying <= 100){
        stressLevel = 5;
    }
    if (current_bpm >= 60 && current_bpm < 70 && current_crying > 90 && current_crying <= 100){
        stressLevel = 6;
    }
    if (current_bpm >= 70 && current_bpm < 80 && current_crying > 90 && current_crying <= 100){
        stressLevel = 7;
    }
    if (current_bpm >= 80 && current_bpm < 90 && current_crying > 90 && current_crying <= 100){
        stressLevel = 8;
    }
    if (current_bpm >= 90 && current_bpm <= 100 && current_crying > 90 && current_crying <= 100){
        stressLevel = 9;
    }
    return stressLevel;
}

float stressDerivative(float current_bpm, float last_bpm, float current_crying, float last_crying, float time_difference){
    //for this function, you need the current and last measurements of crying and heartbeat, and the time between the samples.
    int stress_change_heartbeat;
    int stress_change_crying;
    int stress_change;
    stress_change_heartbeat = (current_bpm - last_bpm)/time_difference;
    stress_change_crying = (current_crying - last_crying)/time difference;
    //when the stress is k1-k5, the stress change of crying is twice as big as the stress change of heartbeat. at k6-k9, crying doesnt change.
    if (stress_change_crying < stress_change_heartbeat){
        stress_change = stress_change_heartbeat;
    }
    else{
        stress_change = (stress_change_crying/2 + stress_change_heartbeat)/2;
    }
    return stress_change;
}

void pathfinding(struct controller *baby) {

    initialization_FA (baby); // Initialization of Frequency and Amplitude at K9
    bool check = new_cell(baby); // Program for decisions for testing next neighbouring cell

    if (check == true) {

        baby->baseline_bpm = baby->current_bpm;
        baby->baseline_crying = baby->current_crying;

        SendMotorCommand(baby->command.frequency, baby->command.amplitude);

        baby->current_state = OBSERVATION;

    } else {
        int frequency = baby->path[baby->depth].position.frequency;
        int amplitude = baby->path[baby->depth].position.amplitude;

        if (frequency == 1 && amplitude == 1) {
            baby->current_state = MAINTAIN;
        } else {
            baby->current_state = FAULT;
    }
    }

    // Next program is to check if our change was successful or not
    correct_cell (baby);



}

// Checking if new cell has changed
bool new_cell (struct controller *baby) {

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

void initialization_FA (struct controller *baby) {
    baby->path[0].position.frequency = 5;
    baby->path[0].position.amplitude = 5;

    baby->command = baby.path[0].position;

    baby->current_state = INITIALIZATION;


}

// Function for updating if it is the correct cell
void correct_cell (struct controller *baby) {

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

void incorrect_cell (struct controller *baby) {
    baby->command = baby->path[baby->depth].position;

    if (SendMotorCommand(baby->command.frequency,
                         baby->command.amplitude)) {

        baby->current_state = RETURN_PREVIOUS_STEP;

    } else {
        baby->current_state = FAULT;
    }
}

// --Function for checking if stress is stable--
// *This function has to be called in a loop that runs it every sample interval*
bool is_stable (struct controller *baby){
    baby->time_since_stability += SAMPLE_INTERVAL; //Every sample round +200ms

    if (baby->time_since_stability < STABILITY_TIME){
        return false; //Ends function if 2000ms haven't passed yet and it is too early to judge baby stress.
    }

    int reference_level = determineStressLevel(baby->stability_reference_bpm, baby->stability_reference_crying); //Use of other function to get reference baby stress for the given cell.

    if (baby->current_stress_level != reference_level){ //Triggering response if baby stress level is different from expected.
        baby->current_state = RETURN_PREVIOUS_STEP;
        return false;
    }
    return true;
}

void panicRecovery(struct position current_position, char last_direction){
//char last_direction should be updated every time a move through the matrix is made, being either L (left) or U (up).
//last_direction does not have to be updated after a panic recovery
//this is only the going back part. it does not backlog, track the amount of recoveries made or anything.
    if (last_direction == 'L'){
        position->frequency--;
    }
    if(last_direction == 'U'){
        position->amplitude--;
    }
}

bool compareStressLevels(float current_stress_level, float previous_stress_level){
    //the inputs needed are the stress level from the previous matrix position and the current stress level (make sure there's enough time in between!!)
    //the function will return true if the stress level has decreased
    if (current_stress_level < previous_stress_level){
        return true;
    }
    else{
        return false;
    }
}

//--Function for recording previous successful attempts into backlog--
void record_success (struct controller *baby){

}

int main (void) {

    struct controller baby = {0}; // Initialising variable baby and the characteristic variables of the structures to 0.
    baby.depth = 0;
    baby.knownDepth = 0;





    baby.current_stress_level = determineStressLevel(baby.current_bpm, baby.current_crying);

    pathfinding{&baby};








}
