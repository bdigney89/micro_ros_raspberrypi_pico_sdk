#include <stdio.h>
#include "pico/stdlib.h" // Include the standard library for Raspberry Pi Pico

extern "C" {
#include <rcl/rcl.h> // Main ROS 2 client library
#include <rcl/error_handling.h> // Error handling for ROS 2
#include <rclc/rclc.h> // C library for ROS 2
#include <rclc/executor.h> // Executor for ROS 2
#include <rmw_microros/rmw_microros.h> // Middleware for micro-ROS
#include "std_msgs/msg/string.h" // Standard String message for ROS 2
#include <geometry_msgs/msg/twist.h>

#include "std_msgs/msg/int8.h" // Standard Int8 message for ROS 2

#include "pico_uart_transports.h" // UART transport specific for Pico
}
#include "pico_explorer.hpp"
#include "drivers/st7789/st7789.hpp"
#include "libraries/pico_graphics/pico_graphics.hpp"
#include "libraries/motor2040/motor2040.hpp"
#include "drivers/button/button.hpp"
#include "drivers/pid/pid.hpp"
#include "common/pimoroni_common.hpp"

#include <string> // Include the standard C++ string library

// defines for motors
//  using namespace pimoroni;
using namespace motor;
using namespace encoder;




enum Wheels {
  FL = 2,
  FR = 3,
  RL = 1,
  RR = 0,
};

// The gear ratio of the motor
constexpr float GEAR_RATIO = 50.0f;

// The counts per revolution of the motor's output shaft
//constexpr float COUNTS_PER_REV = MMME_CPR * GEAR_RATIO;
constexpr float COUNTS_PER_REV = 68.7f;    

// The scaling to apply to the motor's speed to match its real-world speed
constexpr float SPEED_SCALE = 15.4f; //1.4 works ??

// How many times to update the motor per second
const uint UPDATES = 100;
constexpr float UPDATE_RATE = 1.0f / (float)UPDATES;
//constexpr float UPDATE_RATE = 0.5f ;

// The time to travel between each random value
constexpr float TIME_FOR_EACH_MOVE = 2.0f;
const uint UPDATES_PER_MOVE = TIME_FOR_EACH_MOVE * UPDATES;

// How many of the updates should be printed (i.e. 2 would be every other update)
const uint PRINT_DIVIDER = 4;

// The speed to drive the wheels at
//constexpr float DRIVING_SPEED = 1.0f; 
constexpr float DRIVING_SPEED = 1.0f; 

// PID values
//constexpr float VEL_KP = 30.0f;   // Velocity proportional (P) gain

constexpr float VEL_KP = 30.4f;   // Velocity proportional (P) gain
constexpr float VEL_KI = 1.2f;    // Velocity integral (I) gain
constexpr float VEL_KD = 1.2f;    // Velocity derivative (D) gain 

/* // works but weak
constexpr float VEL_KP = 1.4f;   // Velocity proportional (P) gain
constexpr float VEL_KI = 0.2f;    // Velocity integral (I) gain
constexpr float VEL_KD = 0.2f;    // Velocity derivative (D) gain  */

/* constexpr float VEL_KP = 20.4f;   // Velocity proportional (P) gain
constexpr float VEL_KI = 10.2f;    // Velocity integral (I) gain
constexpr float VEL_KD = 10.2f;    // Velocity derivative (D) gain
 */
// end defines for motors
// defines for micro ros
constexpr uint LED_PIN = PICO_DEFAULT_LED_PIN; // Define the LED pin number

rcl_subscription_t subscriber; // Declare the ROS 2 subscriber
geometry_msgs__msg__Twist subscriber_msg; // Declare the ROS 2 message
rcl_publisher_t publisher; // Declare the ROS 2 publisher
//rcl_timer_t timer; // Declare the ROS 2 timer
std_msgs__msg__String publisher_msg; // Declare the ROS 2 message

bool message_send = false; // Flag for message sending

const char * subscriber_topic_name = "/cmd_vel";
const char * node_name = "pico_cntrl_node";
const char * publisher_topic_name = "odom_publisher_topic";
//const char * node_name = "pico_node";
const int frec = 10; //publication frequency in Hz

// Define the states
enum states {
  WAITING_AGENT,
  AGENT_AVAILABLE,
  AGENT_CONNECTED,
  AGENT_DISCONNECTED
} state;

// end defines for micro ros
// fuctions for motor

// Create an array of motor pointers
const pin_pair motor_pins[] = {motor2040::MOTOR_A, motor2040::MOTOR_B,
                               motor2040::MOTOR_C, motor2040::MOTOR_D};
const uint NUM_MOTORS = count_of(motor_pins);
Motor *motors[NUM_MOTORS];

// Create an array of encoder pointers
const pin_pair encoder_pins[] = {motor2040::ENCODER_A, motor2040::ENCODER_B,
                                 motor2040::ENCODER_C, motor2040::ENCODER_D};
const char* ENCODER_NAMES[] = {"RR", "RL", "FL", "FR"};
const uint NUM_ENCODERS = count_of(encoder_pins);
Encoder *encoders[NUM_ENCODERS];

// Create the user button
Button user_sw(motor2040::USER_SW);

// Create an array of PID pointers
PID vel_pids[NUM_MOTORS];




rcl_node_t node; // Declare the ROS 2 node
rcl_allocator_t allocator; // Declare the memory allocator
rclc_support_t support; // Declare the ROS 2 support
rclc_executor_t executor; // Declare the ROS 2 executor
rcl_timer_t timer; // Declare the ROS 2 timer

#define CHECK_RET(ret) if (ret != RCL_RET_OK) { rcl_reset_error(); } // Macro for silent error handling

void publisher_content(rcl_timer_t *timer, int64_t last_call_time) {

    publisher_msg.data.data = const_cast<char *>("Hello World from bdigney"); // Directly assign the C string
    publisher_msg.data.size = strlen(publisher_msg.data.data); // Set the size of the string
    publisher_msg.data.capacity = publisher_msg.data.size + 1; // Set the capacity of the string
    
    rcl_ret_t ret = rcl_publish(&publisher, &publisher_msg, NULL); // Publish the message
    CHECK_RET(ret); // Check and handle the return value

    message_send = true; // Set the flag indicating the message was sent
    //gpio_put(LED_PIN, 1); // Turn on the LED
}

void subscription_callback(const void * msgin){
    //const std_msgs__msg__Int8 * msg = (const std_msgs__msg__Int8 *)msgin;
    const  geometry_msgs__msg__Twist * msg = (const geometry_msgs__msg__Twist *)msgin;

    uint max_steps_taken =100;
    Encoder::Capture captures[NUM_MOTORS];
    //float scale_for_angular =  1.0;

    for(auto i = 0u; i < NUM_MOTORS; i++) {
        vel_pids[i] = PID(VEL_KP, VEL_KI, VEL_KD, UPDATE_RATE);
    }
    
    float forward = (float) msg->linear.x ;
    float right = (float)msg->linear.y ;
    float clockwise = (float) msg->angular.z;  // * scale_for_angular;

    float frVel = (forward + right + clockwise); //0-- -
    float flVel = (forward - right - clockwise);  //0++
    float brVel = (forward - right + clockwise); //0+- -
    float blVel = (forward + right - clockwise);  //0-+

    //Set the motor objects to the output value for motor control and additional scaling
	//Find the maximum speed
	float topVel= 0.0f;
	if(topVel < fabs(frVel)) {topVel = fabs(frVel);}
	if(topVel < fabs(flVel)) {topVel = fabs(flVel);}
	if(topVel < fabs(brVel)) {topVel = fabs(brVel);}
	if(topVel < fabs(blVel)) {topVel = fabs(blVel);}
	
	//Scale motor power if it is above 100%
	if(topVel > 1.0f) {   
		frVel /= topVel;
		flVel /= topVel;
		brVel /= topVel;
		blVel /= topVel;
	}
    // send speeds to controller 
    float scale_for12v = COUNTS_PER_REV*1.5f; //20.0f;

   

    vel_pids[FL].setpoint =  flVel*scale_for12v;
    vel_pids[FR].setpoint = frVel* scale_for12v;
    vel_pids[RL].setpoint =   blVel* scale_for12v;
    vel_pids[RR].setpoint = brVel * scale_for12v; 



    for (uint step = 0; step < max_steps_taken; ++step) {

        // Capture the state of all the encoders
        for(auto i = 0u; i < NUM_MOTORS; i++) {
        captures[i] = encoders[i]->capture();
        }
        for(auto i = 0u; i < NUM_MOTORS; i++) {
        // Calculate the acceleration to apply to the motor to move it closer to the velocity setpoint
        float accel = vel_pids[i].calculate(captures[i].revolutions_per_second());
        //float accel = vel_pids[i].calculate((captures[i].frequency())/COUNTS_PER_REV);

        // Accelerate or decelerate the motor
        motors[i]->speed(motors[i]->speed() + (accel * UPDATE_RATE));
        }

       
    //sleep_ms(UPDATE_RATE * 1000.0f);
    sleep_ms(1.6f);

    }

    // Stop all the motors
    for(auto m = 0u; m < NUM_MOTORS; m++) {
        motors[m]->disable();
    }
}

bool pingAgent() {
    const int timeout_ms = 100; // Timeout of 100ms
    const uint8_t attempts = 1; // Number of attempts

    rcl_ret_t ret = rmw_uros_ping_agent(timeout_ms, attempts); // Ping the micro-ROS agent
    return (ret == RCL_RET_OK); // Return true if ping succeeded, false otherwise
}

void createEntities() {
    allocator = rcl_get_default_allocator(); // Get the default memory allocator

    rcl_ret_t ret = rclc_support_init(&support, 0, NULL, &allocator); // Initialize the support
    CHECK_RET(ret); // Check and handle the return value

    ret = rclc_node_init_default(&node, node_name, "", &support); // Initialize the node
    CHECK_RET(ret); // Check and handle the return value

    // add subscriber
    ret = rclc_subscription_init_default(
            &subscriber,
            &node,
            //ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, Int8),
            ROSIDL_GET_MSG_TYPE_SUPPORT(geometry_msgs, msg, Twist),

            subscriber_topic_name); // Initialize the subscriber
    CHECK_RET(ret); // Check and handle the return value
    // add publisher

       ret = rclc_publisher_init_default(
            &publisher,
            &node,
            ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String),
            publisher_topic_name); // Initialize the publisher
    CHECK_RET(ret); // Check and handle the return value
    
    int period_ms = 1000 / frec;
    ret=rclc_timer_init_default2(
		&timer,
		&support,
		RCL_MS_TO_NS(period_ms),
		publisher_content,
        true);
    CHECK_RET(ret); // Check and handle the return value
    
    const rosidl_message_type_support_t * type_support =
	    ROSIDL_GET_MSG_TYPE_SUPPORT(std_msgs, msg, String);
        
    //
    ret = rclc_executor_init(&executor, &support.context, 3, &allocator);
    CHECK_RET(ret); // Check and handle the return value

    ret = rclc_executor_add_timer(&executor, &timer);
    CHECK_RET(ret); // Check and handle the return value

    ret = rclc_executor_add_subscription(&executor,
			&subscriber,
			&subscriber_msg,
			&subscription_callback,
			ON_NEW_DATA);
    CHECK_RET(ret); // Check and handle the return value



}

void destroyEntities() {
    rmw_context_t * rmw_context = rcl_context_get_rmw_context(&support.context); // Get the RMW context
    (void) rmw_uros_set_context_entity_destroy_session_timeout(rmw_context, 0); // Set the destruction timeout
    
    rcl_ret_t ret;

    ret = rcl_subscription_fini(&subscriber, &node); // Finalize the subscriber
    CHECK_RET(ret); // Check and handle the return value
    
     ret = rcl_publisher_fini(&publisher, &node); // Finalize the publisher
    CHECK_RET(ret); // Check and handle the return value

    ret = rclc_executor_fini(&executor); // Finalize the executor
    CHECK_RET(ret); // Check and handle the return value
    
    ret = rcl_node_fini(&node); // Finalize the node
    CHECK_RET(ret); // Check and handle the return value

    ret = rclc_support_fini(&support); // Finalize the support
    CHECK_RET(ret); // Check and handle the return value
}

void handle_state_waiting_agent() {
    state = pingAgent() ? AGENT_AVAILABLE : WAITING_AGENT; // If ping successful, go to AGENT_AVAILABLE, otherwise stay in WAITING_AGENT
}

void handle_state_agent_available() {
    createEntities(); // Create ROS 2 entities
    state = AGENT_CONNECTED; // Go to AGENT_CONNECTED state
}

void handle_state_agent_connected() {
    if (pingAgent()) {
        rclc_executor_spin_some(&executor, RCL_MS_TO_NS(100)); // Execute ROS 2 executor to process messages every 100 millisecond
    } else {
        state = AGENT_DISCONNECTED; // If ping fails, go to AGENT_DISCONNECTED
    }
}

void handle_state_agent_disconnected() {
    destroyEntities(); // Destroy ROS 2 entities
    state = WAITING_AGENT; // Return to WAITING_AGENT state
}

void state_machine() {
    switch (state) {
        case WAITING_AGENT:
            handle_state_waiting_agent(); // Handle WAITING_AGENT state
            break;
        case AGENT_AVAILABLE:
            handle_state_agent_available(); // Handle AGENT_AVAILABLE state
            break;
        case AGENT_CONNECTED:
            handle_state_agent_connected(); // Handle AGENT_CONNECTED state
            break;
        case AGENT_DISCONNECTED:
            handle_state_agent_disconnected(); // Handle AGENT_DISCONNECTED state
            break;
        default:
            break;
    }
}

int main() {
    stdio_init_all(); // Initialize standard I/O

    // motor setup
  // Fill the arrays of motors, encoders, and pids, and initialise them
  for(auto i = 0u; i < NUM_MOTORS; i++) {
    motors[i] = new Motor(motor_pins[i], NORMAL_DIR, SPEED_SCALE);
    motors[i]->init();

    encoders[i] = new Encoder(pio0, i, encoder_pins[i], PIN_UNUSED, NORMAL_DIR, COUNTS_PER_REV, true);
    encoders[i]->init();

    vel_pids[i] = PID(VEL_KP, VEL_KI, VEL_KD, UPDATE_RATE);
  }
  motors[RR]->direction(REVERSED_DIR);
  encoders[RR]->direction(REVERSED_DIR);

  // Enable all motors
  for(auto i = 0u; i < NUM_MOTORS; i++) {
    motors[i]->enable();
  }

  uint update = 0;
  uint print_count = 0;
  uint sequence = 0;

  //Encoder::Capture captures[NUM_MOTORS];

  uint max_steps_taken = 40;
  uint steps_taken =0;
//end motor setup

    rmw_uros_set_custom_transport(
        true,
        NULL,
        pico_serial_transport_open,
        pico_serial_transport_close,
        pico_serial_transport_write,
        pico_serial_transport_read
    ); // Set the custom serial transport for micro-ROS

    gpio_init(LED_PIN); // Initialize the LED pin
    gpio_set_dir(LED_PIN, GPIO_OUT); // Set the LED pin direction to output

    allocator = rcl_get_default_allocator(); // Get the default memory allocator
    state = WAITING_AGENT; // Initialize the state to WAITING_AGENT

    while (true) {


        state_machine(); // Handle the state machine

        if (message_send) {
            message_send = false; // Reset the flag
        } else {
            gpio_put(LED_PIN, 0); // Turn off the LED if no new message was sent
        }
    }
    
    return 0; // End of the program
}