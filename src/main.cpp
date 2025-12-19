#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <geometry_msgs/msg/vector3.h>

// ==========================
// PINS
// ==========================
const int PIN_MOTOR_L = 14; 
const int PIN_MOTOR_R = 15; 
const int PIN_DIR_L   = 16; 
const int PIN_DIR_R   = 17;
const int PIN_BRAKE   = 18; 
const int DEBUG_LED     = 9; // Onboard LED

// ==========================
// CONFIG
// ==========================
const int STOP_VAL    = 127; 
const int DEAD_ZONE   = 5;   
const int MAX_PWM     = 100; 

// ==========================
// GLOBALS
// ==========================
rcl_subscription_t subscriber;
geometry_msgs__msg__Vector3 manual_msg; 

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;

unsigned long last_msg_time = 0;
const unsigned long SAFETY_TIMEOUT_MS = 500;

// ==========================
// MOTOR LOGIC
// ==========================
void setMotor(int pinPWM, int pinDir, int cmdVal, bool invertDir) {
    int pwmOut = 0;
    bool dirOut = HIGH; 

    if (abs(cmdVal - STOP_VAL) < DEAD_ZONE) {
        pwmOut = 0;
    } else if (cmdVal > STOP_VAL) {
        dirOut = LOW; 
        pwmOut = map(cmdVal, STOP_VAL + DEAD_ZONE, 255, 0, MAX_PWM);
    } else {
        dirOut = HIGH;
        pwmOut = map(cmdVal, STOP_VAL - DEAD_ZONE, 0, 0, MAX_PWM);
    }
    if (invertDir) dirOut = !dirOut;
    pwmOut = constrain(pwmOut, 0, MAX_PWM);
    digitalWrite(pinDir, dirOut);
    analogWrite(pinPWM, pwmOut);
}

void runMotorLogic(int cmdLeft, int cmdRight, float brake_req) {
    if (millis() - last_msg_time > SAFETY_TIMEOUT_MS) {
        digitalWrite(PIN_BRAKE, HIGH); 
        analogWrite(PIN_MOTOR_L, 0);
        analogWrite(PIN_MOTOR_R, 0);
        return;
    }
    if (brake_req > 0.5) {
        digitalWrite(PIN_BRAKE, HIGH);
        cmdLeft = 127; cmdRight = 127; 
    } else {
        digitalWrite(PIN_BRAKE, LOW); 
    }
    setMotor(PIN_MOTOR_L, PIN_DIR_L, cmdLeft, false);
    setMotor(PIN_MOTOR_R, PIN_DIR_R, cmdRight, true);
}

// ==========================
// CALLBACK
// ==========================
void subscription_callback(const void * msgin) {
  const geometry_msgs__msg__Vector3 * msg = (const geometry_msgs__msg__Vector3 *)msgin;
  last_msg_time = millis(); 
  runMotorLogic((int)msg->x, (int)msg->y, (float)msg->z);
}

// ==========================
// SETUP
// ==========================
void setup() {
    Serial.begin(115200);
    set_microros_serial_transports(Serial);
    
    analogWriteResolution(8); 
    pinMode(PIN_MOTOR_L, OUTPUT); pinMode(PIN_MOTOR_R, OUTPUT);
    pinMode(PIN_DIR_L, OUTPUT);   pinMode(PIN_DIR_R, OUTPUT);
    pinMode(DEBUG_LED, OUTPUT);
    
    digitalWrite(PIN_BRAKE, HIGH); 
}

// ==========================
// LOOP
// ==========================
void loop() {
    static bool connected = false;

    // A. CONNECTION STATE MACHINE
    if (!connected) {
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
            allocator = rcl_get_default_allocator();
            rclc_support_init(&support, 0, NULL, &allocator);
            rclc_node_init_default(&node, "pico_driver", "", &support);

            rclc_subscription_init_default(
                &subscriber, &node,
                ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Vector3),
                "manual_control"
            );

            rclc_executor_init(&executor, &support.context, 1, &allocator);
            rclc_executor_add_subscription(&executor, &subscriber, &manual_msg, &subscription_callback, ON_NEW_DATA);
            
            connected = true;
            digitalWrite(DEBUG_LED, HIGH); // LED ON = CONNECTED
        }
    } else {
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
            rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10)); 
        } else {
            rcl_subscription_fini(&subscriber, &node);
            rcl_node_fini(&node);
            rclc_executor_fini(&executor);
            rclc_support_fini(&support);
            
            connected = false;
            digitalWrite(DEBUG_LED, LOW); // LED OFF = DISCONNECTED
        }
    }

    if (millis() - last_msg_time > SAFETY_TIMEOUT_MS) {
         digitalWrite(PIN_BRAKE, HIGH);
         analogWrite(PIN_MOTOR_L, 0);
         analogWrite(PIN_MOTOR_R, 0);
    }
}