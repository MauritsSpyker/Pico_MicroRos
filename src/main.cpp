#include <Arduino.h>
#include <micro_ros_platformio.h>
#include <pio_encoder.h> 

#include <rcl/rcl.h>
#include <rclc/rclc.h>
#include <rclc/executor.h>
#include <std_msgs/msg/int32.h>

// ==========================
// HARDWARE CONFIG
// ==========================
// Left: GPIO 0 & 1
PioEncoder encoderLeft(0); 
// Right: GPIO 2 & 3
PioEncoder encoderRight(2);

const int LED_PIN = 9; // Your debug LED

// ==========================
// ROS GLOBALS
// ==========================
rcl_publisher_t pub_left;
rcl_publisher_t pub_right;
std_msgs__msg__Int32 msg_left;
std_msgs__msg__Int32 msg_right;

rclc_executor_t executor;
rclc_support_t support;
rcl_allocator_t allocator;
rcl_node_t node;
rcl_timer_t timer;

bool connected = false;

// ==========================
// TIMER CALLBACK
// ==========================
// This runs only when connected, inside the executor spin
void timer_callback(rcl_timer_t * timer, int64_t last_call_time) {
  (void) last_call_time; 
  if (timer != NULL) {
    // 1. Read & Publish Left
    msg_left.data = encoderLeft.getCount();
    rcl_publish(&pub_left, &msg_left, NULL);

    // 2. Read & Publish Right
    msg_right.data = encoderRight.getCount();
    rcl_publish(&pub_right, &msg_right, NULL);
  }
}

// ==========================
// STATE MACHINE HELPERS
// ==========================
// Initialize all ROS entities
bool create_ros_entities() {
    allocator = rcl_get_default_allocator();

    // Init Options
    if (rclc_support_init(&support, 0, NULL, &allocator) != RCL_RET_OK) return false;

    // Init Node
    if (rclc_node_init_default(&node, "pico_encoder_node", "", &support) != RCL_RET_OK) return false;

    // Init Publishers
    if (rclc_publisher_init_default(&pub_left, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "pico/left_encoder") != RCL_RET_OK) return false;
    if (rclc_publisher_init_default(&pub_right, &node, ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int32), "pico/right_encoder") != RCL_RET_OK) return false;

    // Init Timer (100ms = 10Hz)
    if (rclc_timer_init_default(&timer, &support, RCL_MS_TO_NS(100), timer_callback) != RCL_RET_OK) return false;

    // Init Executor
    if (rclc_executor_init(&executor, &support.context, 1, &allocator) != RCL_RET_OK) return false;
    if (rclc_executor_add_timer(&executor, &timer) != RCL_RET_OK) return false;

    return true;
}

// Destroy all ROS entities to clean up memory
void destroy_ros_entities() {
    rcl_publisher_fini(&pub_left, &node);
    rcl_publisher_fini(&pub_right, &node);
    rcl_timer_fini(&timer);
    rclc_executor_fini(&executor);
    rcl_node_fini(&node);
    rclc_support_fini(&support);
}

// ==========================
// SETUP
// ==========================
void setup() {
    // 1. Hardware Init
    pinMode(LED_PIN, OUTPUT);
    digitalWrite(LED_PIN, LOW); // Off initially

    // 2. Encoder Init (Always running in background via PIO)
    encoderLeft.begin();
    encoderRight.begin();

    // 3. Serial Transport Init
    Serial.begin(115200);
    set_microros_serial_transports(Serial);
}

// ==========================
// LOOP (STATE MACHINE)
// ==========================
void loop() {
    // STATE 1: DISCONNECTED
    if (!connected) {
        // Ping the agent
        if (rmw_uros_ping_agent(100, 1) == RMW_RET_OK) {
            // Attempt to create ROS entities
            if (create_ros_entities()) {
                connected = true;
                digitalWrite(LED_PIN, HIGH); // LED Solid = Connected
            } else {
                // If creation failed, clean up any partial garbage
                destroy_ros_entities();
            }
        }
    } 
    // STATE 2: CONNECTED
    else {
        // Spin the executor to handle the timer callback
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(10));

        // Periodically check if agent is still alive
        // (Using a lightweight ping every loop is okay, or you can check only on errors)
        if (rmw_uros_ping_agent(100, 1) != RMW_RET_OK) {
            // Connection lost! Teardown everything.
            destroy_ros_entities();
            connected = false;
            digitalWrite(LED_PIN, LOW); // LED Off = Disconnected
        }
    }
}

// ==========================================
// THE MAGIC LINKER FIX
// ==========================================
extern "C" {
    bool __atomic_test_and_set(volatile void *ptr, int memorder) {
        (void)memorder;
        noInterrupts();
        volatile bool *p = (volatile bool *)ptr;
        bool old = *p;
        *p = true;
        interrupts();
        return old;
    }

    void __atomic_clear(volatile void *ptr, int memorder) {
        (void)memorder;
        noInterrupts();
        volatile bool *p = (volatile bool *)ptr;
        *p = false;
        interrupts();
    }
}