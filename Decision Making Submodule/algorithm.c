// Possible algorithm structure.

static enum state st = INITIALIZATION;  // current state 
static int replay_index = 0;            // PANIC_RECOVERY: which path cell is being replayed
static bool bad[5][5];                  // backlog: cells that failed or are dead ends, index [F-1][A-1]

// Sends a command and restarts the timers. The baseline is the measurements of the last good cell.
static void send_command(struct controller *c, struct position pos, uint32_t now) {
    c->command = pos;
    SendMotorCommand(pos.frequency, pos.amplitude);
    c->baseline_bpm = c->path[c->depth].bpm;
    c->baseline_crying = c->path[c->depth].crying;
    c->stability_reference_bpm = c->current_bpm;
    c->stability_reference_crying = c->current_crying;
    c->last_rocking_change_time = now;
    c->time_since_stability = now;
}

static void mark_bad(struct position p) {
    bad[p.frequency - 1][p.amplitude - 1] = true;
}

// Sets freq_tried / amp_tried for the cell we are standing on: true if that move is not possible or is in the backlog.
static void refresh_flags(struct controller *c) {
    struct position p = c->path[c->depth].position;
    c->freq_tried = (p.frequency == 1) || bad[p.frequency - 2][p.amplitude - 1];
    c->amp_tried  = (p.amplitude == 1) || bad[p.frequency - 1][p.amplitude - 2];
}

// Stable = BPM stayed within BPM_STABILITY_THRESHOLD of the reference for STABILITY_TIME. The reference follows the signal.
static bool is_stable(struct controller *c, uint32_t now) {
    if (fabsf(c->current_bpm - c->stability_reference_bpm) > BPM_STABILITY_THRESHOLD) {
        c->stability_reference_bpm = c->current_bpm;
        c->time_since_stability = now;
    }
    return (now - c->time_since_stability) >= STABILITY_TIME;
}

// Compares with the baseline: -1 = stress lower, 0 = same, +1 = higher. BPM first, crying as fallback.
static int stress_change(const struct controller *c) {
    float db = c->current_bpm - c->baseline_bpm;
    float dc = c->current_crying - c->baseline_crying;
    if (db <= -BPM_CHANGE_THRESHOLD) return -1;
    if (db >= BPM_CHANGE_THRESHOLD) return 1;
    if (dc <= -CRY_CHANGE_THRESHOLD) return -1;
    if (dc >= CRY_CHANGE_THRESHOLD) return 1;
    return 0;
}

// Tries F-1, then A-1 (skipping the backlog). If neither is possible it is a dead end: step back one cell.
static void next_move(struct controller *c, uint32_t now) {
    refresh_flags(c);
    struct position p = c->path[c->depth].position;

    if (!c->freq_tried) {
        c->freq_tried = true;
        p.frequency--;
    } else if (!c->amp_tried) {
        c->amp_tried = true;
        p.amplitude--;
    } else {
        mark_bad(p);                                      // if cell does not lead to solution
        if (c->depth == 0) { st = FAULT; return; }
        c->depth--;
        send_command(c, c->path[c->depth].position, now);
        st = RETURN_PREVIOUS_STEP;
        return;
    }
    send_command(c, p, now);
    st = OBSERVATION;
}

// The tested cell lowered stress by one level: it becomes the new last good cell.
static void accept(struct controller *c, uint32_t now) {
    c->depth++;
    c->recoveries = 0;                                    // progress made: recoveries only count failures in a row
    c->path[c->depth].position = c->command;
    c->path[c->depth].bpm = c->current_bpm;
    c->path[c->depth].crying = c->current_crying;
    if (c->depth > c->knownDepth) c->knownDepth = c->depth;
    if (c->command.frequency == 1 && c->command.amplitude == 1) { st = MAINTAIN; return; }   // K1 reached
    next_move(c, now);
}

// Panic jump/block: go back to F5A5 (K9), then replay the known path one cell at a time.
static void begin_panic(struct controller *c, uint32_t now) {
    if (++c->recoveries > MAX_RECOVERIES) { st = FAULT; return; }
    replay_index = 0;
    send_command(c, c->path[0].position, now);
    st = PANIC_RECOVERY;
}

// Call every SAMPLE_INTERVAL ms with the newest BPM, crying and the time in ms.
void decision_step(struct controller *c, float bpm, float crying, uint32_t now) {
    c->current_bpm = bpm;
    c->current_crying = crying;
    uint32_t elapsed = now - c->last_rocking_change_time;

    switch (st) {

    case INITIALIZATION:
        if (!c->initialized) {
            c->initialized = true;
            c->path[0].position = (struct position){5, 5};
            send_command(c, c->path[0].position, now);
        } else if (elapsed >= MIN_RESPONSE && is_stable(c, now)) {
            c->path[0].bpm = bpm;                         // K9 reference values
            c->path[0].crying = crying;
            next_move(c, now);
        }
        break;

    case OBSERVATION:
        if (elapsed < MIN_RESPONSE) break;
        if (c->depth > 0 && fabsf(bpm - c->path[0].bpm) <= BPM_MATCH_THRESHOLD) {   // back at K9 values = panic
            mark_bad(c->command);
            begin_panic(c, now);
            break;
        }
        if (!is_stable(c, now)) {
            if (elapsed >= MAX_OBSERVATION) st = FAULT;
            break;
        }
        {
            int change = stress_change(c);
            if (change < 0) {
                accept(c, now);
            } else if (change > 0 || elapsed >= NO_CHANGE_WAIT) {   // worse, or no change for long enough
                mark_bad(c->command);
                send_command(c, c->path[c->depth].position, now);
                st = RETURN_PREVIOUS_STEP;
            }
        }
        break;

    case RETURN_PREVIOUS_STEP:
        if (!(elapsed >= MIN_RESPONSE && is_stable(c, now))) {
            if (elapsed >= MAX_OBSERVATION) st = FAULT;
            break;
        }
        if (fabsf(bpm - c->path[c->depth].bpm) > BPM_MATCH_THRESHOLD) {   // not back at the recorded values: panic happened
            begin_panic(c, now);
            break;
        }
        c->path[c->depth].bpm = bpm;
        c->path[c->depth].crying = crying;
        next_move(c, now);
        break;

    case PANIC_RECOVERY:
        {
            uint32_t need = (replay_index == 0) ? PANIC_WAIT : MIN_RESPONSE;
            if (elapsed < need || !is_stable(c, now)) break;
            if (fabsf(bpm - c->path[replay_index].bpm) > BPM_MATCH_THRESHOLD) {   // replay step did not match: panic again
                begin_panic(c, now);
                break;
            }
            if (replay_index == c->depth) {               // back at the last good cell
                next_move(c, now);
                break;
            }
            replay_index++;
            send_command(c, c->path[replay_index].position, now);
        }
        break;

    case MAINTAIN:   // keep the current command
    case FAULT:      // TODO: decide what the cradle should do (e.g. keep the last safe command)
        break;
    }
}