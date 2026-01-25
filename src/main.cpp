#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <pio_encoder.h> 

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/vector3.h> 

// ==========================================
//    CONFIGURATION
// ==========================================

const float MAX_SPEED_MPS = 2.0; 

// Motor Logic
const bool INVERT_LEFT_MOTOR  = false; 
const bool INVERT_RIGHT_MOTOR = true; 

// ==========================================
//    PINS
// ==========================================
PioEncoder encoderLeft(2);  
PioEncoder encoderRight(0); 

const int PIN_L_PWM = 11; 
const int PIN_R_PWM = 7; 
const int PIN_L_DIR = 13; 
const int PIN_R_DIR = 9; 
const int PIN_START_L = 12;
const int PIN_START_R = 8;
const int LED_PIN = 18;

// ==========================================
//    ROS GLOBALS
// ==========================================
rcl_publisher_t pub_encoders;
rcl_subscription_t sub_commands; 

geometry_msgs__msg__Vector3 msg_enc;
geometry_msgs__msg__Vector3 msg_cmd; 

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

bool connected = false;
unsigned long last_cmd_time = 0;

// ==========================================
//    HELPER FUNCTIONS
// ==========================================

void enable_motors() {
    // START = HIGH (Driver Enabled, Active Braking if PWM is 0)
    digitalWrite(PIN_START_L, HIGH);
    digitalWrite(PIN_START_R, HIGH);
    // Ensure PWM is 0 for holding
    analogWrite(PIN_L_PWM, 0);
    analogWrite(PIN_R_PWM, 0);
}

void set_motor_speed(int pwm_pin, int dir_pin, float target_vel_mps, bool invert) {
    bool forward = (target_vel_mps >= 0);
    
    // Map Speed (m/s) to PWM (0-255)
    float ratio = abs(target_vel_mps) / MAX_SPEED_MPS;
    if (ratio > 1.0) ratio = 1.0; 
    
    int pwm_val = (int)(ratio * 255.0);

    // Deadband
    if (pwm_val < 15) pwm_val = 0;

    // Write to Pins
    bool pin_state = forward ? LOW : HIGH;
    if (invert) pin_state = !pin_state; 

    digitalWrite(dir_pin, pin_state);
    analogWrite(pwm_pin, pwm_val);
}

void free_motors() {
    
    digitalWrite(PIN_START_L, LOW);
    digitalWrite(PIN_START_R, LOW);
    
    analogWrite(PIN_L_PWM, 0);
    analogWrite(PIN_R_PWM, 0);

    digitalWrite(PIN_L_DIR, LOW);
    digitalWrite(PIN_R_DIR, HIGH); 
}

// ==========================================
//    CALLBACKS
// ==========================================

void cmd_callback(const void * msgin) {
    const geometry_msgs__msg__Vector3 * msg = (const geometry_msgs__msg__Vector3 *)msgin;
    last_cmd_time = millis();
    
    // Check if both wheels are commanded to stop
    if (abs(msg->x) < 0.01 && abs(msg->y) < 0.01) {
        enable_motors();
        
        // FORCE SYMMETRY: Write both Directions to LOW (or HIGH) manually.
        // This ensures both drivers are in the exact same electrical state.
        digitalWrite(PIN_L_DIR, LOW); 
        digitalWrite(PIN_R_DIR, HIGH);
        
        // Ensure 0 PWM
        analogWrite(PIN_L_PWM, 0);
        analogWrite(PIN_R_PWM, 0);
    } 
    else {
        // Moving: Use standard logic (which will invert one side)
        enable_motors();
        set_motor_speed(PIN_L_PWM, PIN_L_DIR, msg->x, INVERT_LEFT_MOTOR);
        set_motor_speed(PIN_R_PWM, PIN_R_DIR, msg->y, INVERT_RIGHT_MOTOR);
    }
}

// Timer: Publish Encoders
void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  (void) last_call_time; 
  if (timer != NULL) {
    msg_enc.x = (float)encoderLeft.getCount();
    msg_enc.y = (float)encoderRight.getCount();
    rcl_publish(&pub_encoders, &msg_enc, NULL);
  }
}

// ==========================================
//    SETUP & LOOP
// ==========================================
bool create_ros_entities() {
    allocator = rcl_get_default_allocator();
    rclc_support_init(&support, 0, NULL, &allocator);
    rclc_node_init_default(&node, "pico_hardware_node", "", &support);

    rclc_publisher_init_default(&pub_encoders, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "pico/encoders");
    
    rclc_subscription_init_default(&sub_commands, &node,
        ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3), "pico/wheel_cmd");

    rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(20), timer_callback);

    rclc_executor_init(&executor, &support.context, 2, &allocator);
    rclc_executor_add_timer(&executor, &timer);
    rclc_executor_add_subscription(&executor, &sub_commands, &msg_cmd, &cmd_callback, ON_NEW_DATA);

    return true;
}

void destroy_ros_entities() {
    rcl_publisher_fini(&pub_encoders, &node);
    rcl_subscription_fini(&sub_commands, &node);
    rcl_timer_fini(&timer);
    rclc_executor_fini(&executor);
    rcl_node_fini(&node);
    rclc_support_fini(&support);
}

void setup() {
    pinMode(LED_PIN, OUTPUT);
    pinMode(PIN_L_PWM, OUTPUT); pinMode(PIN_R_PWM, OUTPUT);
    pinMode(PIN_L_DIR, OUTPUT); pinMode(PIN_R_DIR, OUTPUT);
    pinMode(PIN_START_L, OUTPUT);
    pinMode(PIN_START_R, OUTPUT);
    
    // Default state: Active Braking / Enabled
    enable_motors();
    
    set_motor_speed(PIN_L_PWM, PIN_L_DIR, 0, INVERT_LEFT_MOTOR);
    set_motor_speed(PIN_R_PWM, PIN_R_DIR, 0, INVERT_RIGHT_MOTOR);

    encoderLeft.begin();
    encoderRight.begin();
    encoderRight.flip();

    Serial.begin(115200);
    set_microros_serial_transports(Serial);
}

void loop() {
    if (!connected) {
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
            if (create_ros_entities()) {
                connected = true;
                digitalWrite(LED_PIN, HIGH);
                
                // --- CRITICAL FIX ---
                // Reset the watchdog timer immediately upon connection.
                // This prevents the watchdog from firing instantly before the first command arrives.
                last_cmd_time = millis(); 
            } else {
                destroy_ros_entities();
            }
        }
    } else {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));
        
        // --- SAFETY WATCHDOG ---
        // If PC stops talking for 0.5s, Release Brakes (Free Roll)
        if (millis() - last_cmd_time > 500) { 
             free_motors();
        }
        
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
            destroy_ros_entities();
            connected = false;
            digitalWrite(LED_PIN, LOW);
            free_motors();
        }
    }
}
extern "C" { bool __atomic_test_and_set(volatile void *p, int m) { (void)m; noInterrupts(); volatile bool *x=(volatile bool*)p; bool o=*x; *x=true; interrupts(); return o; } void __atomic_clear(volatile void *p, int m) { (void)m; noInterrupts(); volatile bool *x=(volatile bool*)p; *x=false; interrupts(); } }