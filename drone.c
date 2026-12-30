#include <stdio.h>
#include <ctype.h>
#include <math.h>

#define MASS          1.0f
#define GRAVITY       9.81f
#define STEPS_PER_SEC 100
#define DT            (1.0f / STEPS_PER_SEC)
#define MIN_THRUST    0.0f
#define MAX_THRUST    (2.0f * MASS * GRAVITY)
#define KP            0.5f
#define KD            1.414f
#define TARGET        10.0f
#define LANDING_SPEED 1.0f    // m/s, setpoint ramp-down rate
#define FINAL_SPEED   0.3f   // m/s, descending as the ground approaches
#define FINAL_HEIGHT  2.0f   // m, setpoint at which deceleration begins
#define TOUCHDOWN     0.05f   // m, considered to have landed
#define LOG_EVERY     (STEPS_PER_SEC / 10)   // record every 0.1 seconds

typedef enum { DISARMED, ARMED, TAKEOFF, HOVER, LANDING } State;

typedef struct {
    float height;
    float velocity;
    float thrust;
    float setpoint;
    State state;
} Drone;

// Turn the enum state into teks, so the state can be readable in the ouput
const char *state_name(State state) {
    switch (state) {
    case DISARMED: return "DISARMED";
    case ARMED:    return "ARMED";
    case TAKEOFF:  return "TAKEOFF";
    case HOVER:    return "HOVER";
    case LANDING:  return "LANDING";
    }
    return "?";
}

// return 1: run the simulation
// return 0: don't run the simulation
int handle_command(Drone *drone, char command) {
    switch (command) {
    case 'r':
        // cannot run the r command if the state are not DISARMED
        if (drone->state != DISARMED) break;
        drone->state = ARMED;
        return 1;
    case 't':
        // cannot run the takeoff if the state are not ARMED
        if (drone->state != ARMED) break;
        drone->setpoint = TARGET;
        drone->state = TAKEOFF;
        return 1;
    case 'l':
        // landing only possible when the drone is HOVERING
        if (drone->state != HOVER) break;
        drone->state = LANDING;
        return 1;
    case 's':
    case 'a':
        return 1;
    case 'q':
        return 0;
    default:
        printf("Unknown Command: '%c'\n", command);
        return 0;
    }
    printf("Rejected: '%c' cannot be stated %s.\n", command, state_name(drone->state));
    return 0;
}

void pd_control(Drone *drone, float v_target) {
    // e = setpoint / h
    float e = drone->setpoint - drone->height;
    // T = (m*g) + (Kp*e) + Kd(v_target - v)
    drone->thrust = (MASS * GRAVITY) + (KP * e) + (KD * (v_target - drone->velocity));

    // limiting the thrust so that it remains between a minimum and a maximum value. This prevents:
    // The thrust value required by the formula that cannot be produced by the motor. While the figure is mathematically valid, it is physically unachievable.
    // This technique is called clamping or saturation.
    if (drone->thrust < MIN_THRUST) drone->thrust = MIN_THRUST;
    if (drone->thrust > MAX_THRUST) drone->thrust = MAX_THRUST;
}

void update_state(Drone *drone) {
    switch (drone->state) {
    case DISARMED:
    case ARMED:
        drone->thrust = 0.0f;
        break;
    case TAKEOFF:
        pd_control(drone, 0.0f);
        if (fabsf(drone->setpoint - drone->height) < 0.1f && fabsf(drone->velocity) < 0.1f) {
            drone->state = HOVER;
        }
        break;
    case HOVER:
        pd_control(drone, 0.0f);
        break;
    case LANDING:
        float speed = (drone->setpoint > FINAL_HEIGHT) ? LANDING_SPEED : FINAL_SPEED;
        drone->setpoint -= speed * DT;
        if (drone->setpoint < 0.0f) drone->setpoint = 0.0f;
        pd_control(drone, drone->setpoint > 0.0f ? -speed : 0.0f);
        if (drone->setpoint <= 0.0f && drone->height <= TOUCHDOWN) {
            drone->state = DISARMED;
            drone->thrust = 0.0f;
        }
        break;
    }
}

void update_physics(Drone *drone) {
    // Calculate the accel
    // a = (T - (m*g)) / m
    float a = (drone->thrust - (MASS * GRAVITY)) / MASS;
    // Update v
    // new_v = old_v + (a*dt)
    drone->velocity += a * DT;
    // Update the height
    // new_h = old_h + (v*dt)
    drone->height   += drone->velocity * DT;
    if (drone->height <= 0.0f) {
        drone->height = 0.0f;
        drone->velocity = 0.0f;
    }
}

void print_status(const Drone *drone) {
    printf("%-8s | h: %5.2f m | v: %5.2f m/s | T: %5.2f N\n",
           state_name(drone->state), drone->height, drone->velocity, drone->thrust);
}

void run_seconds(Drone *drone, int seconds, FILE *log, long *steps) {
    for (int i = 1; i <= seconds * STEPS_PER_SEC; i++) {
        update_state(drone);
        update_physics(drone);
        (*steps)++;

        if (*steps % LOG_EVERY == 0) {
            fprintf(log, "%.1f,%s,%.2f,%.2f,%.2f\n",
                    (double)*steps / STEPS_PER_SEC, state_name(drone->state),
                    drone->height, drone->velocity, drone->thrust);
        }
        if (i % STEPS_PER_SEC == 0) print_status(drone);
    }
}

int main(void) {
    Drone drone = {0.0f, 0.0f, 0.0f, 0.0f, DISARMED};
    char command;
    int ch;
    long steps = 0;

    FILE *log = fopen("flight.csv", "w");
    if (log == NULL) {
        printf("Failed to open flight.csv.\n");
        return 1;
    }
    fprintf(log, "time,state,height,velocity,thrust\n");

    print_status(&drone);
    do {
        printf("\n[r] arm, [t] takeoff, [l] land, [s] 1s, [a] 20s, [q] quit: ");
        if (scanf(" %c", &command) != 1) break;
        while ((ch = getchar()) != '\n' && ch != EOF);
        command = tolower((unsigned char)command);

        if (handle_command(&drone, command)) {
            run_seconds(&drone, command == 'a' ? 20 : 1, log, &steps);
        }
    } while (command != 'q');

    fclose(log);

    printf("Final height: %.2f m\n", drone.height);
    return 0;
}