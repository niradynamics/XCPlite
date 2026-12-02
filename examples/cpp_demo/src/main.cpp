// cpp_demo xcplib C++ example

#include <atomic>   // for std::atomic
#include <csignal>  // for signal(), SIGINT, SIGTERM
#include <cstdint>  // for uintxx_t
#include <cstring>  // for memset
#include <iostream> // for std::cout
#include <thread>   // for std::thread

#include "a2l.hpp"    // for xcplib A2l generation application programming interface
#include "xcplib.hpp" // for xcplib application programming interface

#include "lookup.hpp"  // for lookup_table::LookupTableT
#include "sig_gen.hpp" // for signal_generator::SignalGenerator

// NIRA added headers
#include <stdlib.h>
#include <unistd.h>
#include <ctype.h>
#include <getopt.h>
#include <fstream>

//-----------------------------------------------------------------------------------------------------
// XCP parameters
#define OPTION_PROJECT_NAME "cpp_demo"  // A2L project name
#define OPTION_PROJECT_EPK "NIRA XCPLite" // EPK version string
#define OPTION_USE_TCP false            // TCP or UDP
#define OPTION_SERVER_PORT 5555         // Port
#define OPTION_SERVER_ADDR {0, 0, 0, 0} // Bind addr, 0.0.0.0 = ANY
#define OPTION_QUEUE_SIZE (1024 * 256)  // Size of the measurement queue in bytes
#define OPTION_LOG_LEVEL 4              // Log level, 0 = no log, 1 = error, 2 = warning, 3 = info, 4 = debug

//-----------------------------------------------------------------------------------------------------
// Demo calibration parameters

struct ParametersT {
    uint16_t counter_max; // Maximum value for the counter
    uint32_t delay_us;    // Sleep time in microseconds for the main loop
};

// Default values
const ParametersT kParameters = {.counter_max = 1000, .delay_us = 20000};

//-----------------------------------------------------------------------------------------------------
// Demo global measurement values

uint8_t temperature = 50; // In Celsius
double speed = 0.0f;      // Speed in km/h

// NIRA VARIABLES
static int8_t AxleHeightRear = 100;
static uint8_t SuspensionOperationMode = 2;
static int16_t LatAcc = 100;
static int16_t LonAcc = -100;
static uint16_t Velocity = 10000;
static uint32_t Odometer = 1000;
static uint64_t GpsTime = 1234567;
static double AmbientTemperature = 20.0;
static float EngineTorque = 1250.0;
static bool BrakingInProgress = true;

static uint32_t ls_NdSwcDebugDataStream[100];

//-----------------------------------------------------------------------------------------------------
// Demo signal generator class

constexpr double kPi = 3.14159265358979323846;
constexpr double k2Pi = (kPi * 2);
constexpr uint32_t kMainloop20MsEventPeriodNs = 20 * 1000 * 1000;

// Default parameter values for multiple instances
const signal_generator::SignalParametersT kSignalParameters1 = {
    .ampl = 12.5,
    .phase = 0.0,
    .offset = 0.0,
    .period = 0.4, // s
    .lookup =
        {
            .values = {0.0f, 0.5f, 1.0f, 0.50f, 0.0f, -0.5f, -1.0f, -0.5f, 0.0f, 0.0f, 0.0f},
#ifdef CANAPE_24
            .lookup_axis = {0.0f, 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f},
#endif
        },
    .delay_us = 1000,                                   // us
    .signal_type = signal_generator::SignalTypeT::SINE, // Type of the signal
};
const signal_generator::SignalParametersT kSignalParameters2 = {
    .ampl = 80.0,
    .phase = kPi / 2,
    .offset = 0.0,
    .period = 10.0, // s
    .lookup =
        {
            .values = {0.0f, 0.1f, 0.3f, 0.6f, 0.8f, 1.0f, 0.80f, 0.6f, 0.3f, 0.1f, 0.0f},
#ifdef CANAPE_24
            .lookup_axis = {0.0f, 0.1f, 0.2f, 0.3f, 0.4f, 0.5f, 0.6f, 0.7f, 0.8f, 0.9f, 1.0f},
#endif
        },
    .delay_us = 1000,                                   // us
    .signal_type = signal_generator::SignalTypeT::SINE, // Type of the signal
};

//-----------------------------------------------------------------------------------------------------

// Signal handler for clean shutdown
static volatile sig_atomic_t running = 1;
static void sig_handler(int sig) { running = 0; }

/* NIRA STUFF */
enum PROTOCOL {
    UNDEFINED,
    TCP,
    UDP,
    CAN
};

struct RunArguments {
    enum PROTOCOL protocol = UNDEFINED;
    uint16_t port = 0;
    char xcp_file[1024] = {};
    char can_interface[64] = "can0";
    uint32_t cro_id = 0x555;
    uint32_t dto_id = 0x556;
    bool seed_key = false;
};

static bool parse_can_id(const char *value, uint32_t *id) {
    char *end = nullptr;
    unsigned long parsed = strtoul(value, &end, 0);
    if (value[0] == '\0' || *end != '\0' || parsed > 0x1FFFFFFFUL) {
        return false;
    }
    *id = static_cast<uint32_t>(parsed);
    return true;
}

static bool parse_args(int argc, char *argv[], struct RunArguments* parsed_args) {
    int opt;
    int port = -1;

    // Define long options
    static struct option long_options[] = {
        {"protocol", required_argument, 0, 'p'},
        {"port",     required_argument, 0, 'P'},
        {"interface", required_argument, 0, 'i'},
        {"cro-id", required_argument, 0, 'c'},
        {"dto-id", required_argument, 0, 'd'},
        {"file", required_argument, 0, 'f'},
        {"seed-key", no_argument, 0, 's'},
        {"help",     no_argument,       0, 'h'},
        {0, 0, 0, 0}
    };

    while ((opt = getopt_long(argc, argv, "p:P:i:c:d:f:sh", long_options, NULL)) != -1) {
        switch (opt) {
            case 'p': {
                if (strcasecmp(optarg, "TCP") == 0)
                {
                    parsed_args->protocol = TCP;
                }
                else if (strcasecmp(optarg, "UDP") == 0) {
                    parsed_args->protocol = UDP;
                }
                else if (strcasecmp(optarg, "CAN") == 0) {
                    parsed_args->protocol = CAN;
                } else {
                    fprintf(stderr, "Error: protocol must be TCP, UDP, or CAN\n");
                    return false;
                }
                break;
            }

            case 'P': {
                port = atoi(optarg);
                if (port <= 0 || port > 65535) {
                    fprintf(stderr, "Error: port must be a valid integer between 1 and 65535\n");
                    return false;
                }
                parsed_args->port = port;
                break;
            }

            case 'i': {
                strncpy(parsed_args->can_interface, optarg, sizeof(parsed_args->can_interface) - 1);
                parsed_args->can_interface[sizeof(parsed_args->can_interface) - 1] = '\0';
                break;
            }

            case 'c': {
                if (!parse_can_id(optarg, &parsed_args->cro_id)) {
                    fprintf(stderr, "Error: CRO ID must be a valid 11-bit or 29-bit CAN identifier\n");
                    return false;
                }
                break;
            }

            case 'd': {
                if (!parse_can_id(optarg, &parsed_args->dto_id)) {
                    fprintf(stderr, "Error: DTO ID must be a valid 11-bit or 29-bit CAN identifier\n");
                    return false;
                }
                break;
            }

            case 'f': {
                strncpy(parsed_args->xcp_file, optarg, sizeof(parsed_args->xcp_file) - 1);
                break;
            }

            case 's':
                // Enable the built-in seed/key exchange for this run.
                parsed_args->seed_key = true;
                break;

            case 'h':
            default:
                printf("Usage:\n");
                printf("  %s --protocol TCP|UDP --port <number> [--file <path>] [--seed-key]\n", argv[0]);
                printf("  %s --protocol CAN [--interface can0] [--cro-id 0x555] [--dto-id 0x556] [--file <path>] [--seed-key]\n", argv[0]);
                printf("  --seed-key  Lock CAL/PAG and DAQ using the built-in demo algorithm (default off)\n");
                return false;
        }
    }

    // Validate required arguments
    if (parsed_args->protocol == UNDEFINED) {
        fprintf(stderr, "Error: protocol is required\n");
        return false;
    }

    if (parsed_args->protocol != CAN && port == -1) {
        fprintf(stderr, "Error: port is required for TCP and UDP\n");
        return false;
    }

    return true;
}

int main(int argc, char* argv[]) {
    struct RunArguments run_args;
    if (!parse_args(argc, argv, &run_args))
    {
        return 1;
    }

    const bool datalog_provided = run_args.xcp_file[0] != '\0';
    std::ifstream stream;
    if (datalog_provided)
    {
        // Initialize for reading
        stream.open(run_args.xcp_file);
        // Move to start
        stream.seekg(28+140*400);
    }

    std::cout << "\nXCP cpp_demo C++ xcplib demo\n" << std::endl;
    signal(SIGINT, sig_handler);
    signal(SIGTERM, sig_handler);

    // Set log level (1-error, 2-warning, 3-info, 4-show XCP commands)
    XcpSetLogLevel(OPTION_LOG_LEVEL);

    // Initialize the XCP singleton, activate XCP, must be called before starting the server
    // If XCP is not activated, the server will not start and all XCP instrumentation will be passive with minimal overhead
    XcpInit(OPTION_PROJECT_NAME, OPTION_PROJECT_EPK, true);

    // Configure protected resources before starting the transport.
    if (run_args.seed_key && !XcpSetSeedKeyProtection(XCP_SEED_KEY_CAL_PAG | XCP_SEED_KEY_DAQ)) {
        std::cerr << "Failed to enable XCP seed and key" << std::endl;
        return 1;
    }

    // Initialize either the existing Ethernet server or the Classical CAN server.
    uint8_t addr[4] = OPTION_SERVER_ADDR;
#ifdef XCPLIB_ENABLE_SOCKETCAN
    tXcpCanServerConfig can_config = {};
#endif
    bool server_started = false;
    if (run_args.protocol == CAN) {
#ifdef XCPLIB_ENABLE_SOCKETCAN
        can_config.interface_name = run_args.can_interface;
        can_config.cro_id = run_args.cro_id;
        can_config.dto_id = run_args.dto_id;
        can_config.cro_extended = run_args.cro_id > 0x7FF;
        can_config.dto_extended = run_args.dto_id > 0x7FF;
        can_config.mode = XCP_CAN_CLASSIC;
        can_config.max_payload_size = 8;
        can_config.enable_brs = false;
        server_started = XcpCanServerInit(&can_config, OPTION_QUEUE_SIZE);
#else
        std::cerr << "XCP on CAN requires a Linux SocketCAN build" << std::endl;
        return 1;
#endif
    } else {
        server_started = XcpEthServerInit(addr, run_args.port, run_args.protocol == TCP, OPTION_QUEUE_SIZE);
    }
    if (!server_started) {
        std::cerr << "Failed to initialize XCP server" << std::endl;
        return 1;
    }

    // Generate transport-correct A2L metadata; CAN always rewrites the file to avoid reusing an Ethernet A2L.
    bool a2l_initialized;
    if (run_args.protocol == CAN) {
#ifdef XCPLIB_ENABLE_SOCKETCAN
        a2l_initialized = A2lInitCan(&can_config, A2L_MODE_WRITE_ALWAYS | A2L_MODE_FINALIZE_ON_CONNECT | A2L_MODE_AUTO_GROUPS);
#else
        a2l_initialized = false;
#endif
    } else {
        a2l_initialized = A2lInit(addr, run_args.port, run_args.protocol == TCP, A2L_MODE_WRITE_ONCE | A2L_MODE_FINALIZE_ON_CONNECT | A2L_MODE_AUTO_GROUPS);
    }
    if (!a2l_initialized) {
        std::cerr << "Failed to initialize A2L generator" << std::endl;
        if (run_args.protocol == CAN) {
#ifdef XCPLIB_ENABLE_SOCKETCAN
            XcpCanServerShutdown();
#endif
        } else {
            XcpEthServerShutdown();
        }
        return 1;
    }

    // Create a calibration segment wrapper for the struct 'ParametersT' and use its default values in constant 'kParameters'
    // This calibration segment has a working page (RAM) and a reference page (FLASH), it creates a MEMORY_SEGMENT in the A2L file
    // It provides safe (thread safe against XCP modifications), lock-free and consistent access to the calibration parameters
    // It supports XCP/ECU independent page switching, checksum calculation and reinitialization (copy reference page to working page)
    auto calseg = xcplib::CreateCalSeg("kParameters", &kParameters);

    // Add the calibration segment description as a typedef instance to the A2L file
    A2lTypedefBegin(ParametersT, &kParameters, "A2L Typedef for ParametersT");
    A2lTypedefParameterComponent(counter_max, "Maximum counter value", "", 0, 2000);
    A2lTypedefParameterComponent(delay_us, "Mainloop delay time in us", "us", 0, 999999);
    A2lTypedefEnd();
    calseg.CreateA2lTypedefInstance("ParametersT", "Main parameters");

    // Local variables
    uint16_t counter = 0;
    uint64_t loop_time = 0;
    uint64_t loop_cycletime = 0;
    constexpr size_t kHistogramSize = 256;
    uint32_t loop_histogram[kHistogramSize];
    memset(loop_histogram, 0, sizeof(loop_histogram));
    double sum = 0, channel1 = 0, channel2 = 0;
    tXcpEventId mainloop20ms_event = XCP_UNDEFINED_EVENT_ID;

    // Create a measurement event 'mainloop'
    DaqCreateEvent(mainloop);

    // Register the local measurement variables 'loop_counter', 'loop_time', 'loop_cycletime', 'loop_histogram' and 'sum'
    A2lSetStackAddrMode(mainloop);
    A2lCreateMeasurement(counter, "Mainloop loop counter");
    A2lCreateLinearConversion(clock_ticks, "Conversion from clock ticks to milliseconds", "ms", 1.0 / 1000.0, 0.0);
    A2lCreatePhysMeasurement(loop_cycletime, "Mainloop cycle time", "conv.clock_ticks", 0.0, 0.05);
    A2lCreateMeasurementArray(loop_histogram, "Mainloop cycle time histogram");
    A2lCreateMeasurement(sum, "Sum of SigGen1 and SigGen2 value");

    // Signal generator C++ class demo
    // See sig_gen.cpp for details how to measure instance members and stack variables in member functions
    // Create 2 signal generator instances of class SignalGenerator with individual parameters
    // Note that the signal generator threads register measurements in the A2L file as well
    // This is not in conflict because the main thread has already registered its measurements above
    // Otherwise use A2lLock() and A2lUnlock() to avoid race conditions when registering measurements, the A2L generator macros for are not thread safe by itself
    signal_generator::SignalGenerator signal_generator_1("SigGen1", &kSignalParameters1);
    signal_generator::SignalGenerator signal_generator_2("SigGen2", &kSignalParameters2);

    // Create the 20 ms event after mainloop and the two signal generator events.
    mainloop20ms_event = XcpCreateEvent("mainloop20ms", kMainloop20MsEventPeriodNs, 0);

    // Register the absolute-addressed measurements on the dedicated 20 ms event.
    A2lLock();
    A2lSetAbsoluteAddrMode_i(mainloop20ms_event);
    A2lCreateLinearConversion(temperature, "Temperature in °C from unsigned byte", "°C", 1.0, -50.0);
    A2lCreatePhysMeasurement(temperature, "Motor temperature in °C", "conv.temperature", -50.0, 200.0);
    A2lCreatePhysMeasurement(speed, "Speed in km/h", "km/h", 0, 250.0);
    A2lCreatePhysMeasurement(AxleHeightRear, "Axle height on rear axle", A2lCreateLinearConversion(AxleHeightRear, "Conversion for axle height", "mm", 0.5, 0.0), 0.0, 0.0);
    A2lCreateMeasurement(SuspensionOperationMode, "Suspension ");
    A2lCreatePhysMeasurement(LatAcc, "Longitudinal acceleration", A2lCreateLinearConversion(LatAcc, "Conversion for lateral acceleration", "m/s2", 1.0 / 128.0, 0.0), 0.0, 0.0);
    A2lCreatePhysMeasurement(LonAcc, "Longitudinal acceleration", A2lCreateLinearConversion(LonAcc, "Conversion for longitudinal acceleration", "m/s2", 1.0 / 128.0, 0.0), 0.0, 0.0);
    A2lCreatePhysMeasurement(Velocity, "Vehicle velocity", A2lCreateLinearConversion(Velocity, "Conversion for velocity", "m/s", 1.0 / 128.0, 0.0), 0.0, 0.0);
    A2lCreatePhysMeasurement(Odometer, "Odometer", A2lCreateLinearConversion(Odometer, "Conversion for odometer", "m", 1000.0, 0.0), 0.0, 0.0);
    A2lCreatePhysMeasurement(GpsTime, "GNSS Time", A2lCreateLinearConversion(GpsTime, "Conversion GPSTime", "s", 0.5, 0.0), 0.0, 0.0);
    A2lCreatePhysMeasurement(AmbientTemperature, "Outside air temperature", "degC", 0.0, 0.0);
    A2lCreatePhysMeasurement(EngineTorque, "Engine torque", "Nm", 0.0, 0.0);
    A2lCreateMeasurement(BrakingInProgress, "Braking in progress flag");
    for (int i = 0; i < sizeof(ls_NdSwcDebugDataStream) / sizeof(ls_NdSwcDebugDataStream[0]); i++) {
        // Build the exact A2L symbol name expected by the toolchain for each stream slot.
        char buf[64];
        char comment[80];
        sprintf(buf, "ls_NdSwcDebugDataStream_%02d", i);
        sprintf(comment, "NdSwcXcpVars.ls_NdSwcDebugDataStream.%02d", i);

        // Register the measurement with the custom symbol name instead of the default instance.member format.
        A2lCreateMeasurement_(NULL, buf, A2lGetTypeId(ls_NdSwcDebugDataStream[i]), A2lGetAddr_((uint8_t *)&ls_NdSwcDebugDataStream[i]), A2lGetAddrExt_(), NULL, 0.0, 0.0,
                              comment);
    }
    A2lUnlock();

    sleepUs(100000);
    A2lFinalize(); // @@@@ TEST: Manually finalize the A2L file to make it visible without XCP tool connect

    // Main loop
    std::cout << "Starting main loop..." << std::endl;
    while (running) {
        // Access the calibration parameters 'delay' and 'counter_max' safely
        // Use RAII guard for automatic lock/unlock the calibration parameter segment 'calseg'
        {
            auto parameters = calseg.lock();

            // Increment the local measurement variable 'loop_counter' using the calibration parameter 'counter_max' as a limit
            counter++;
            if (counter > parameters->counter_max)
                counter = 0;

        } // Guard automatically unlocks here

        // Measure and calculate the mainloop cycle time
        uint64_t last_loop_time = loop_time;
        loop_time = clockGetUs();
        loop_cycletime = loop_time - last_loop_time;
        loop_histogram[loop_cycletime >= (1000000 / 10) * (kHistogramSize - 1) ? (kHistogramSize - 1) : loop_cycletime / (1000000 / 10)]++;

        // Sum the values of signal generator 1+2 into the local variable sum
        channel1 = signal_generator_1.GetValue();
        channel2 = signal_generator_2.GetValue();
        sum = channel1 + channel2;

        // Update some more local and global variables
        if (counter == 0) {
            temperature += 1;
            if (temperature > 150)
                temperature = 0; // Reset temperature to -50 °C
        }
        speed += (250.0f - speed) * 0.0001;
        if (speed > 245.0f)
            speed = 0; // Reset speed to 0 km/h

        
        if (datalog_provided)
        {
            if (XcpIsDaqRunning())
            {
                // Update the data array until file is exhausted
                if (!stream.eof())
                {
                    stream.read(reinterpret_cast<char*>(&ls_NdSwcDebugDataStream[0]), 400);
                }
            }
            else if (stream.tellg() != (28+140*400))
            {
                // Reset when not logging
                stream.seekg(28+140*400);
            }
        }

        // Trigger the XCP measurement mainloop for temperature, speed, loop_counter and sum
        DaqTriggerEvent(mainloop);
        // Trigger the 20 ms event together with the mainloop event on each loop iteration.
        if (mainloop20ms_event != XCP_UNDEFINED_EVENT_ID) {
            DaqTriggerEvent_i(mainloop20ms_event);
        }

        sleepUs(calseg.lock()->delay_us);
    } // while (running)

    // Cleanup
    XcpDisconnect();
    if (run_args.protocol == CAN) {
#ifdef XCPLIB_ENABLE_SOCKETCAN
        XcpCanServerShutdown();
#endif
    } else {
        XcpEthServerShutdown();
    }

    return 0;
}
