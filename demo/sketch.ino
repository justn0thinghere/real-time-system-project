#include <Arduino.h>
#include <ESP32Servo.h>
#include "esp_timer.h"

/*
 Test modes
 1 = part 2, normal run     (TripPlanner does 30 ms of work per job)
 2 = part 2, stress test    (TripPlanner does 90 ms of work per job)
 3 = part 3, FIFO link      (scripted messages)
 4 = part 3, urgent-first   (same scripted messages)
 
 The scripted messages in 3 and 4 are: routine at 0 ms, routine at 2 ms, urgent at 4 ms.
 
 DEMO VERSION, for showing the system: there is one push button for each test, 1 to 4. A test runs until the door has opened and closed fully 3 times,
 with at most 2 obstructions in each cycle, and prints its summary. 
 Then press another button (or the same one) to run the next test, without restarting the simulation.
 The measured results for the report come from the main sketch, not this one.
 */
enum LinkPolicy : uint8_t { LINK_POLICY_FIFO, LINK_POLICY_URGENT_FIRST };

struct TestMode {
  int number;
  const char* name;
  uint32_t tripPlannerWorkMs;
  LinkPolicy linkPolicy;
  bool scriptedMessages;     // true: message bursts (part 3), false: obstructions (part 2)
};

static const TestMode TEST_MODES[] = {
  { 1, "Part 2 normal test",        30, LINK_POLICY_URGENT_FIRST, false },
  { 2, "Part 2 stress test",        90, LINK_POLICY_URGENT_FIRST, false },   // only the work changes
  { 3, "Part 3, FIFO link",         30, LINK_POLICY_FIFO,         true  },
  { 4, "Part 3, urgent-first link", 30, LINK_POLICY_URGENT_FIRST, true  },   // only the link rule changes
};
static const int TEST_COUNT = sizeof(TEST_MODES) / sizeof(TEST_MODES[0]);

// The test chosen by the last button press. Only changed while no test is running.
static const TestMode* volatile currentTest = &TEST_MODES[0];

// ---------------------------------------------------------------------------
// Settings shared by all test modes
// ---------------------------------------------------------------------------

// timing of the whole run
static const uint32_t START_DELAY_MS = 500;    // the periodic tasks start this long after boot
static const uint32_t DRAIN_TIME_MS = 1000;    // extra time at the end so the last jobs can finish

// demo tests: each started by its own button; its length comes from the door cycle (see planDemoTest)
static const uint32_t DEMO_DOOR_CYCLES = 3;                    // full open -> closed -> open cycles
static const uint32_t DEMO_OBSTRUCTIONS_PER_CYCLE = 2;         // 0, 1 or 2; each one stops a closing door
static const uint32_t DEMO_OBSTRUCTION_INTO_CLOSING_MS = 300;  // about how far into a closing it lands
static const uint32_t DEMO_START_MARGIN_MS = 50;               // time zero is at least this long after the press
static_assert(DEMO_OBSTRUCTIONS_PER_CYCLE <= 2, "at most 2 obstructions per door cycle");

// periodic tasks (period = deadline for both)
static const uint32_t DOOR_STATUS_PERIOD_MS = 50;
static const uint32_t DOOR_STATUS_WORK_MS = 4;
static const uint32_t TRIP_PLANNER_PERIOD_MS = 100;
static const uint32_t WORK_CHUNK_MS = 10;      // TripPlanner logs a line after every 10 ms chunk
static const uint32_t LOGGER_PERIOD_MS = 200;

// test obstructions (part 2): when the demo plans one, it lands 15 ms after a TripPlanner release
static const uint32_t TEST_OBSTRUCTION_OFFSET_MS = 15;   // lands 15 ms into a TripPlanner job

// scripted message bursts (part 3): start 20 ms after a TripPlanner release, urgent at +4 ms
static const uint32_t MESSAGE_BURST_OFFSET_MS = 20;
static const uint32_t BURST_URGENT_AT_MS = 4;

// the link and message deadlines
static const uint32_t LINK_TRANSMISSION_US = 10000;   // 10 ms to send one message
static const uint32_t URGENT_DEADLINE_MS = 30;        // obstruction -> door stopped. Set before testing, not tuned
static const uint32_t ROUTINE_DEADLINE_MS = 100;      // only reported, not enforced

// door movement
static const int DOOR_OPEN_ANGLE = 90;
static const int DOOR_CLOSED_ANGLE = 0;
static const int DOOR_CLOSING_STEP_DEGREES = 5;    // per DoorStatus job
static const int DOOR_OPENING_STEP_DEGREES = 10;   // opens faster than it closes
static const uint32_t DOOR_WAIT_STEPS = 20;        // 20 jobs x 50 ms = door stays open/closed for 1 s

// Task priorities, higher number = more important.
// Note: Arduino's own loop() task runs at priority 1.
static const UBaseType_t PRIORITY_TEST_ROUTINE = 6;   // test only, needs to fire at exact times
static const UBaseType_t PRIORITY_OBSTRUCTION = 5;
static const UBaseType_t PRIORITY_DOOR_MOTOR = 5;
static const UBaseType_t PRIORITY_LINK = 4;           // every alert has to go through here
static const UBaseType_t PRIORITY_DOOR_STATUS = 3;
static const UBaseType_t PRIORITY_TRIP_PLANNER = 2;   // heavy but can wait
static const UBaseType_t PRIORITY_LOGGER = 1;

// Pins (ESP32-C3 DevKitM-1).
// Staying away from 2/8 (boot), 18/19 (USB) and 20/21 (Serial).
static const uint8_t OBSTRUCTION_BUTTON_PIN = 4;   // button to GND, acts as the door sensor
static const uint8_t TEST_PULSE_OUTPUT_PIN = 5;    // test routine pulls this low,
static const uint8_t TEST_PULSE_INPUT_PIN = 6;     // and it's jumpered to this pin, so it looks like the sensor
static const uint8_t DOOR_SERVO_PIN = 7;
static const uint8_t DOOR_OPEN_LED_PIN = 0;        // green
static const uint8_t DOOR_CLOSING_LED_PIN = 1;     // red
static const uint8_t OBSTRUCTION_LED_PIN = 3;      // yellow - obstruction, door going back open
static const uint8_t TRIP_PLANNER_LED_PIN = 10;    // blue - on while a TripPlanner job runs (for the logic analyser)
static const uint8_t FLOOR_CALL_BUTTON_PIN = 9;    // button to GND, a passenger's floor call
// demo: one button to GND per test. 2 and 8 are boot pins: don't hold those buttons while resetting.
// 18 and 19 are the USB pins, free here because the log uses the normal serial port.
static const uint8_t TEST_BUTTON_PINS[TEST_COUNT] = { 2, 8, 18, 19 };   // tests 1, 2, 3, 4
// careful: pin 9 is also a boot pin, don't hold the button down while resetting



// Types
enum LogEvent : uint8_t {
  LOG_JOB_START,
  LOG_WORK_CHUNK_DONE,
  LOG_JOB_FINISH,
  LOG_MESSAGE_CREATED,
  LOG_MESSAGE_PICKED_BY_LINK,
  LOG_TRANSMISSION_DONE,
  LOG_MESSAGE_DELIVERED,
  LOG_FLOOR_CALLS_PICKED_UP
};

enum LogSource : uint8_t {
  FROM_DOOR_STATUS, FROM_TRIP_PLANNER, FROM_OBSTRUCTION,
  FROM_LINK, FROM_DOOR_MOTOR, FROM_TEST_ROUTINE
};

enum MessageType : uint8_t { ROUTINE_MESSAGE = 0, URGENT_MESSAGE = 1 };
enum DoorAction  : uint8_t { NO_ACTION_DOOR_NOT_CLOSING, STOPPED_AND_REOPENED, STATUS_LIGHT_UPDATED };
enum DoorPhase   : uint8_t { DOOR_OPEN, DOOR_CLOSING, DOOR_CLOSED, DOOR_OPENING };

// A task fills one of these in and LoggerTask prints it later.
// Not every field is used by every event.
struct LogRecord {
  LogEvent event;
  LogSource source;
  uint32_t id;               // job number, or message number for message events
  int64_t loggedAtUs;        // us since time zero
  int64_t startedFromUs;     // job: release time / message: event time / floor calls: oldest call
  int64_t endToEndUs;        // only for delivered messages
  uint32_t deadlineMs;       // 0 means no deadline of its own
  bool deadlineMet;
  MessageType messageType;
  DoorAction doorAction;
  uint16_t chunkNumber;      // TripPlanner chunk x ...
  uint16_t chunkCount;       // ... of y
  uint16_t urgentWaiting;    // queue lengths when the link picked a message
  uint16_t routineWaiting;
  uint16_t floorCallCount;
  bool causedByObstruction;
};

struct Message {
  uint32_t id;
  MessageType type;
  int64_t eventTimeUs;          // time of the obstruction / status update that caused it
  uint32_t obstructionNumber;   // 0 for routine messages
};

struct Door {
  DoorPhase phase;
  int angle;
  uint32_t stepsInPhase;
};

struct JobStats {
  uint32_t released, finished, deadlineMisses;
  int64_t longestResponseUs;
};

struct MessageStats {
  uint32_t created, delivered, deadlineMisses;
  int64_t longestEndToEndUs;
};


// ---------------------------------------------------------------------------
// Time
// Everything is measured in microseconds since the test's time zero.
// ---------------------------------------------------------------------------
static TickType_t testStartTick;    // FreeRTOS tick count at time zero
static int64_t testStartTimeUs;     // esp_timer value at time zero
static const int64_t MICROSECONDS_PER_TICK = 1000000LL / configTICK_RATE_HZ;

// Demo: until a test button is pressed, time zero is when the periodic tasks first ran
// (500 ms after boot) and nothing is measured. The button moves time zero to a later
// TripPlanner release, so DoorStatus and TripPlanner are released together at time zero.
static TickType_t scheduleStartTick;              // first release of DoorStatus and TripPlanner
static int64_t scheduleStartTimeUs;               // esp_timer value at that tick
static volatile bool testStarted = false;         // a test button was pressed and time zero is set
static volatile bool summaryPrinted = true;       // false from the start of a test until its summary is out
static volatile bool testHeaderPending = false;   // LoggerTask prints the test header when this is set
static uint32_t testRunMs = 0;                    // worked out by planDemoTest()
static int64_t testRunUs = 0;
static portMUX_TYPE timeZeroLock = portMUX_INITIALIZER_UNLOCKED;

static inline int64_t microsSinceStart() {
  return esp_timer_get_time() - testStartTimeUs;
}

static inline int64_t tickToMicrosSinceStart(TickType_t tick) {
  return (int64_t)(int32_t)(tick - testStartTick) * MICROSECONDS_PER_TICK;
}

// Is the job released at this tick part of the test? Also gives its release time.
// Both are read in one go, so a test button can't move time zero halfway through.
static bool isTestRelease(TickType_t releaseTick, int64_t& releasedAtUs) {
  portENTER_CRITICAL(&timeZeroLock);
  bool started = testStarted;
  releasedAtUs = tickToMicrosSinceStart(releaseTick);
  portEXIT_CRITICAL(&timeZeroLock);
  return started && releasedAtUs >= 0 && releasedAtUs < testRunUs;
}

static inline TickType_t millisecondsToTicks(uint32_t ms) {
  return pdMS_TO_TICKS(ms);
}

static void waitUntilTick(TickType_t targetTick) {
  TickType_t now = xTaskGetTickCount();
  if ((int32_t)(targetTick - now) > 0) {
    vTaskDelay(targetTick - now);
  }
}



// Fake workload
// Burns a fixed number of loop iterations instead of watching the clock, so 
// if a job gets preempted it actually finishes later.
static uint32_t iterationsPerMillisecond = 1;
static volatile uint32_t busyWorkResult;

static void doBusyWork(uint32_t iterations) {
  uint32_t value = busyWorkResult;
  for (uint32_t i = 0; i < iterations; i++) {
    value = value * 1103515245u + 12345u;
    asm volatile("" : "+r"(value));   // keeps the compiler from optimising the loop away
  }
  busyWorkResult = value;
}

static void doBusyWorkFor(uint32_t ms) {
  doBusyWork(ms * iterationsPerMillisecond);
}

// run once at startup to find out how many iterations = 1 ms on this chip
static void measureBusyWorkSpeed() {
  const uint32_t testIterations = 200000;
  int64_t startUs = esp_timer_get_time();
  doBusyWork(testIterations);
  int64_t elapsedUs = esp_timer_get_time() - startUs;
  iterationsPerMillisecond = (uint32_t)((uint64_t)testIterations * 1000ULL / (uint64_t)elapsedUs);
}


// Logging
// Serial printing is slow, so tasks just drop a record in a queue and the low priority LoggerTask does the actual printing.
static const char* SOURCE_LABEL[] = { "DoorStatus", "TripPlanner", "Obstruction", "Link", "DoorMotor", "TestRoutine" };

static QueueHandle_t logQueue;
static portMUX_TYPE sharedCountersLock = portMUX_INITIALIZER_UNLOCKED;
static volatile uint32_t droppedLogRecords = 0;

static LogRecord newLogRecord(LogEvent event, LogSource source, uint32_t id) {
  LogRecord record = {};
  record.event = event;
  record.source = source;
  record.id = id;
  record.loggedAtUs = microsSinceStart();
  return record;
}

static void addToLog(const LogRecord& record) {
  // don't block - a timed task should never wait on the logger
  if (xQueueSend(logQueue, &record, 0) != pdTRUE) {
    portENTER_CRITICAL(&sharedCountersLock);
    droppedLogRecords++;
    portEXIT_CRITICAL(&sharedCountersLock);
  }
}

static void logJobStart(LogSource source, uint32_t jobNumber, int64_t releaseTimeUs, int64_t startTimeUs) {
  LogRecord record = newLogRecord(LOG_JOB_START, source, jobNumber);
  record.loggedAtUs = startTimeUs;
  record.startedFromUs = releaseTimeUs;
  addToLog(record);
}

static void logJobFinish(LogSource source, uint32_t jobNumber, int64_t releaseTimeUs,
                         int64_t finishTimeUs, uint32_t deadlineMs, bool deadlineMet) {
  LogRecord record = newLogRecord(LOG_JOB_FINISH, source, jobNumber);
  record.loggedAtUs = finishTimeUs;
  record.startedFromUs = releaseTimeUs;
  record.deadlineMs = deadlineMs;
  record.deadlineMet = deadlineMet;
  addToLog(record);
}

// Shared state between tasks
static QueueHandle_t urgentQueue;          // obstruction alerts waiting for the link
static QueueHandle_t routineQueue;         // status updates waiting for the link
static QueueHandle_t deliveryQueue;        // link -> door motor
static SemaphoreHandle_t messagesWaiting;  // counting sem so the link wakes up for either queue
static SemaphoreHandle_t doorLock;         // mutex (has priority inheritance) around the door
static esp_timer_handle_t transmissionTimer;
static TaskHandle_t obstructionTaskHandle;
static TaskHandle_t linkTaskHandle;
static TaskHandle_t testRoutineTaskHandle;
static uint32_t nextMessageNumber = 0;

// floor calls not yet picked up by TripPlanner
static volatile uint32_t pendingFloorCalls = 0;
static volatile int64_t oldestFloorCallTimeUs = 0;

static Door door = { DOOR_OPEN, DOOR_OPEN_ANGLE, 0 };
static Servo doorServo;

static JobStats doorStatusStats = {}, tripPlannerStats = {}, obstructionStats = {};
static MessageStats urgentStats = {}, routineStats = {};

// delivery order, so the summary can show which message went first
static const int MAX_DELIVERIES_RECORDED = 64;
static uint32_t deliveredMessageNumbers[MAX_DELIVERIES_RECORDED];
static MessageType deliveredMessageTypes[MAX_DELIVERIES_RECORDED];
static int deliveriesRecorded = 0;

static bool recordJobFinished(JobStats& stats, int64_t responseTimeUs, uint32_t deadlineMs) {
  bool deadlineMet = responseTimeUs <= (int64_t)deadlineMs * 1000;
  stats.finished++;
  if (!deadlineMet) stats.deadlineMisses++;
  if (responseTimeUs > stats.longestResponseUs) stats.longestResponseUs = responseTimeUs;
  return deadlineMet;
}

// Number the message and put it in the urgent or routine queue.
// Returns 0 if the queue was full (message lost -> counts as not delivered).
static uint32_t sendMessage(LogSource sender, MessageType type, int64_t eventTimeUs, uint32_t obstructionNumber) {
  Message message;

  portENTER_CRITICAL(&sharedCountersLock);
  message.id = ++nextMessageNumber;
  portEXIT_CRITICAL(&sharedCountersLock);

  message.type = type;
  message.eventTimeUs = eventTimeUs;
  message.obstructionNumber = obstructionNumber;

  LogRecord record = newLogRecord(LOG_MESSAGE_CREATED, sender, message.id);
  record.startedFromUs = eventTimeUs;
  record.messageType = type;
  record.causedByObstruction = (obstructionNumber != 0);
  addToLog(record);

  if (type == URGENT_MESSAGE) urgentStats.created++;
  else routineStats.created++;

  QueueHandle_t queue = (type == URGENT_MESSAGE) ? urgentQueue : routineQueue;
  if (xQueueSend(queue, &message, 0) != pdTRUE) return 0;

  xSemaphoreGive(messagesWaiting);
  return message.id;
}


// ---------------------------------------------------------------------------
// ISRs and the transmission timer callback
// ---------------------------------------------------------------------------

// Obstruction sensor (real button or test pulse). Grab the time straight away
// and pass it to ObstructionTask through the notification value.
static void IRAM_ATTR onObstructionDetected() {
  int64_t detectedAtUs = esp_timer_get_time() - testStartTimeUs;
  BaseType_t higherPriorityTaskWoken = pdFALSE;

  if (obstructionTaskHandle) {
    xTaskNotifyFromISR(obstructionTaskHandle, (uint32_t)(int32_t)detectedAtUs,
                       eSetValueWithOverwrite, &higherPriorityTaskWoken);
  }
  if (higherPriorityTaskWoken) portYIELD_FROM_ISR();
}

// Floor call button. We only count it here - TripPlanner collects all the
// waiting calls at the start of its next job.
static void IRAM_ATTR onFloorCallPressed() {
  int64_t pressedAtUs = esp_timer_get_time() - testStartTimeUs;

  portENTER_CRITICAL_ISR(&sharedCountersLock);
  if (pendingFloorCalls == 0) oldestFloorCallTimeUs = pressedAtUs;
  pendingFloorCalls++;
  portEXIT_CRITICAL_ISR(&sharedCountersLock);
}

// Demo test buttons: wake TestRoutineTask and tell it which test to run (0 to 3).
static void IRAM_ATTR onTestButtonPressed(void* testIndex) {
  BaseType_t higherPriorityTaskWoken = pdFALSE;
  if (testRoutineTaskHandle) {
    xTaskNotifyFromISR(testRoutineTaskHandle, (uint32_t)(uintptr_t)testIndex,
                       eSetValueWithOverwrite, &higherPriorityTaskWoken);
  }
  if (higherPriorityTaskWoken) portYIELD_FROM_ISR();
}

// fires when the 10 ms transmission is over
static void onTransmissionFinished(void*) {
  xTaskNotifyGive(linkTaskHandle);
}


// ---------------------------------------------------------------------------
// Tasks
// ---------------------------------------------------------------------------

// ObstructionTask - event driven, prio 5.
// Turns each obstruction into an urgent message for the link.
static void ObstructionTask(void*) {
  for (;;) {
    uint32_t notifiedValue;
    xTaskNotifyWait(0, 0xFFFFFFFF, &notifiedValue, portMAX_DELAY);

    int64_t detectedAtUs = (int32_t)notifiedValue;
    int64_t startedAtUs = microsSinceStart();
    obstructionStats.released++;
    uint32_t obstructionNumber = obstructionStats.released;   // restarts at 1 when the test starts
    logJobStart(FROM_OBSTRUCTION, obstructionNumber, detectedAtUs, startedAtUs);

    sendMessage(FROM_OBSTRUCTION, URGENT_MESSAGE, detectedAtUs, obstructionNumber);

    int64_t finishedAtUs = microsSinceStart();
    recordJobFinished(obstructionStats, finishedAtUs - detectedAtUs, URGENT_DEADLINE_MS);

    // No deadline checked here. The 30 ms deadline is checked in DoorMotorTask,
    // when the door actually stops.
    logJobFinish(FROM_OBSTRUCTION, obstructionNumber, detectedAtUs, finishedAtUs, 0, true);
  }
}

// One step of the door cycle: open -> closing -> closed -> opening -> open ...
// The rules are in their own function so planDemoTest() can run them ahead of time.
static void advanceDoor(Door& d) {
  switch (d.phase) {
    case DOOR_OPEN:
      if (++d.stepsInPhase >= DOOR_WAIT_STEPS) {
        d.phase = DOOR_CLOSING;
        d.stepsInPhase = 0;
      }
      break;

    case DOOR_CLOSING:
      d.angle -= DOOR_CLOSING_STEP_DEGREES;
      if (d.angle <= DOOR_CLOSED_ANGLE) {
        d.angle = DOOR_CLOSED_ANGLE;
        d.phase = DOOR_CLOSED;
      }
      break;

    case DOOR_CLOSED:
      if (++d.stepsInPhase >= DOOR_WAIT_STEPS) {
        d.phase = DOOR_OPENING;
        d.stepsInPhase = 0;
      }
      break;

    case DOOR_OPENING:
      d.angle += DOOR_OPENING_STEP_DEGREES;
      if (d.angle >= DOOR_OPEN_ANGLE) {
        d.angle = DOOR_OPEN_ANGLE;
        d.phase = DOOR_OPEN;
      }
      break;
  }
}

// demo: what the door did during the test, for the summary
static uint32_t doorFullCloses = 0, doorCyclesCompleted = 0, doorReopens = 0;
static bool doorClosedThisCycle = false;

static void moveDoorOneStep(bool partOfTest) {
  xSemaphoreTake(doorLock, portMAX_DELAY);

  DoorPhase before = door.phase;
  advanceDoor(door);
  if (before == DOOR_OPENING && door.phase == DOOR_OPEN) {
    digitalWrite(OBSTRUCTION_LED_PIN, LOW);
  }
  if (partOfTest) {
    if (before == DOOR_CLOSING && door.phase == DOOR_CLOSED) {
      doorFullCloses++;
      doorClosedThisCycle = true;
    }
    if (before == DOOR_OPENING && door.phase == DOOR_OPEN && doorClosedThisCycle) {
      doorCyclesCompleted++;
      doorClosedThisCycle = false;
    }
  }

  doorServo.write(door.angle);
  digitalWrite(DOOR_OPEN_LED_PIN, door.phase == DOOR_OPEN);
  digitalWrite(DOOR_CLOSING_LED_PIN, door.phase == DOOR_CLOSING);

  xSemaphoreGive(doorLock);
}

// DoorStatusTask (every 50 ms, priority 3): moves the door and sends a routine status update.
static void DoorStatusTask(void*) {
  TickType_t releaseTick = scheduleStartTick;
  waitUntilTick(releaseTick);
  for (;;) {
    int64_t releasedAtUs;
    if (!isTestRelease(releaseTick, releasedAtUs)) {
      // Before or after the test. Keep the door moving so the buttons still work,
      // but don't measure or log anything. Between the button press and time zero
      // the door is held fully open, so every test starts from the same place.
      if (!testStarted || releasedAtUs >= testRunUs) moveDoorOneStep(false);
      vTaskDelayUntil(&releaseTick, millisecondsToTicks(DOOR_STATUS_PERIOD_MS));
      continue;
    }
    uint32_t jobNumber = (uint32_t)(releasedAtUs / (DOOR_STATUS_PERIOD_MS * 1000)) + 1;   // job 1 is released at time zero
    doorStatusStats.released++;
    logJobStart(FROM_DOOR_STATUS, jobNumber, releasedAtUs, microsSinceStart());

    doBusyWorkFor(DOOR_STATUS_WORK_MS);
    moveDoorOneStep(true);
    if (!currentTest->scriptedMessages) {
      sendMessage(FROM_DOOR_STATUS, ROUTINE_MESSAGE, microsSinceStart(), 0);
    }

    int64_t finishedAtUs = microsSinceStart();
    bool deadlineMet = recordJobFinished(doorStatusStats, finishedAtUs - releasedAtUs, DOOR_STATUS_PERIOD_MS);
    logJobFinish(FROM_DOOR_STATUS, jobNumber, releasedAtUs, finishedAtUs, DOOR_STATUS_PERIOD_MS, deadlineMet);
    vTaskDelayUntil(&releaseTick, millisecondsToTicks(DOOR_STATUS_PERIOD_MS));
  }
}

// Takes every floor call made since the last TripPlanner job and logs how many there were.
// Returns the number of calls picked up.
static uint32_t pickUpFloorCalls(uint32_t jobNumber, int64_t pickedUpAtUs) {
  portENTER_CRITICAL(&sharedCountersLock);
  uint32_t floorCalls = pendingFloorCalls;
  int64_t  oldestCallUs = oldestFloorCallTimeUs;
  pendingFloorCalls = 0;
  portEXIT_CRITICAL(&sharedCountersLock);
  if (floorCalls > 0) {
    LogRecord record = newLogRecord(LOG_FLOOR_CALLS_PICKED_UP, FROM_TRIP_PLANNER, jobNumber);
    record.loggedAtUs = pickedUpAtUs;
    record.startedFromUs = oldestCallUs;
    record.floorCallCount = (uint16_t)floorCalls;
    addToLog(record);
  }
  return floorCalls;
}

// TripPlannerTask (every 100 ms, priority 2): serves floor calls; the heavy work that gets interrupted.
static void TripPlannerTask(void*) {
  TickType_t releaseTick = scheduleStartTick;
  waitUntilTick(releaseTick);
  uint32_t untimedJobNumber = 0;
  for (;;) {
    int64_t releasedAtUs;
    if (!isTestRelease(releaseTick, releasedAtUs)) {
      // Before or after the test. Still answer floor calls (the log shows each pick-up and
      // the TripPlanner light comes on while it plans), but measure nothing.
      untimedJobNumber++;
      if (pickUpFloorCalls(untimedJobNumber, microsSinceStart()) > 0) {
        digitalWrite(TRIP_PLANNER_LED_PIN, HIGH);
        doBusyWorkFor(currentTest->tripPlannerWorkMs);
        digitalWrite(TRIP_PLANNER_LED_PIN, LOW);
      }
      vTaskDelayUntil(&releaseTick, millisecondsToTicks(TRIP_PLANNER_PERIOD_MS));
      continue;
    }
    uint32_t jobNumber = (uint32_t)(releasedAtUs / (TRIP_PLANNER_PERIOD_MS * 1000)) + 1;   // job 1 is released at time zero
    tripPlannerStats.released++;
    int64_t startedAtUs = microsSinceStart();
    digitalWrite(TRIP_PLANNER_LED_PIN, HIGH);
    logJobStart(FROM_TRIP_PLANNER, jobNumber, releasedAtUs, startedAtUs);

    // Take every floor call made since the last job.
    pickUpFloorCalls(jobNumber, startedAtUs);

    const uint32_t chunksPerJob = currentTest->tripPlannerWorkMs / WORK_CHUNK_MS;
    for (uint32_t chunk = 1; chunk <= chunksPerJob; chunk++) {
      doBusyWorkFor(WORK_CHUNK_MS);
      LogRecord record = newLogRecord(LOG_WORK_CHUNK_DONE, FROM_TRIP_PLANNER, jobNumber);
      record.chunkNumber = (uint16_t)chunk;
      record.chunkCount = (uint16_t)chunksPerJob;
      addToLog(record);
    }

    digitalWrite(TRIP_PLANNER_LED_PIN, LOW);
    int64_t finishedAtUs = microsSinceStart();
    bool deadlineMet = recordJobFinished(tripPlannerStats, finishedAtUs - releasedAtUs, TRIP_PLANNER_PERIOD_MS);
    logJobFinish(FROM_TRIP_PLANNER, jobNumber, releasedAtUs, finishedAtUs, TRIP_PLANNER_PERIOD_MS, deadlineMet);
    vTaskDelayUntil(&releaseTick, millisecondsToTicks(TRIP_PLANNER_PERIOD_MS));
  }
}
// LinkTask - event driven, prio 4.
// Picks the next message, "sends" it for 10 ms, then hands it to the door motor.
static void LinkTask(void*) {
  for (;;) {
    xSemaphoreTake(messagesWaiting, portMAX_DELAY);

    UBaseType_t urgentWaiting = uxQueueMessagesWaiting(urgentQueue);
    UBaseType_t routineWaiting = uxQueueMessagesWaiting(routineQueue);
    // can happen if this signal's message was already taken on an earlier one
    if (urgentWaiting == 0 && routineWaiting == 0) continue;

    QueueHandle_t queueToServe;
    if (currentTest->linkPolicy == LINK_POLICY_FIFO && urgentWaiting && routineWaiting) {
      // FIFO: whichever message is older (lower id) goes first, type doesn't matter
      Message oldestUrgent, oldestRoutine;
      xQueuePeek(urgentQueue, &oldestUrgent, 0);
      xQueuePeek(routineQueue, &oldestRoutine, 0);
      queueToServe = (oldestUrgent.id < oldestRoutine.id) ? urgentQueue : routineQueue;
    } else {
      // urgent-first, or only one kind is waiting: urgent goes first if there is one
      queueToServe = urgentWaiting ? urgentQueue : routineQueue;
    }

    Message message;
    xQueueReceive(queueToServe, &message, 0);

    LogRecord picked = newLogRecord(LOG_MESSAGE_PICKED_BY_LINK, FROM_LINK, message.id);
    picked.messageType = message.type;
    picked.urgentWaiting = (uint16_t)urgentWaiting;
    picked.routineWaiting = (uint16_t)routineWaiting;
    addToLog(picked);

    // The transmission can't be interrupted. We just block on the timer here
    // so the CPU is free for other tasks while it's "on the wire".
    esp_timer_start_once(transmissionTimer, LINK_TRANSMISSION_US);
    ulTaskNotifyTake(pdTRUE, portMAX_DELAY);

    LogRecord sent = newLogRecord(LOG_TRANSMISSION_DONE, FROM_LINK, message.id);
    sent.messageType = message.type;
    addToLog(sent);

    xQueueSend(deliveryQueue, &message, portMAX_DELAY);
  }
}

// DoorMotorTask - receiver, event driven, prio 5.
// Acts on whatever the link delivers and checks the end-to-end deadline.
static void DoorMotorTask(void*) {
  for (;;) {
    Message message;
    xQueueReceive(deliveryQueue, &message, portMAX_DELAY);

    DoorAction action = NO_ACTION_DOOR_NOT_CLOSING;

    xSemaphoreTake(doorLock, portMAX_DELAY);
    if (message.type == URGENT_MESSAGE) {
      if (door.phase == DOOR_CLOSING) {
        // stop where it is and reopen
        door.phase = DOOR_OPENING;
        doorServo.write(door.angle);
        digitalWrite(DOOR_CLOSING_LED_PIN, LOW);
        digitalWrite(OBSTRUCTION_LED_PIN, HIGH);
        action = STOPPED_AND_REOPENED;
        int64_t nowUs = microsSinceStart();
        if (testStarted && nowUs >= 0 && nowUs < testRunUs) doorReopens++;
      }
    } else {
      // routine update, just refresh the "door open" LED
      digitalWrite(DOOR_OPEN_LED_PIN, door.phase == DOOR_OPEN);
      action = STATUS_LIGHT_UPDATED;
    }
    xSemaphoreGive(doorLock);

    int64_t doneAtUs = microsSinceStart();
    int64_t endToEndUs = doneAtUs - message.eventTimeUs;
    bool isUrgent = (message.type == URGENT_MESSAGE);
    MessageStats& stats = isUrgent ? urgentStats : routineStats;
    uint32_t deadlineMs = isUrgent ? URGENT_DEADLINE_MS : ROUTINE_DEADLINE_MS;
    bool deadlineMet = endToEndUs <= (int64_t)deadlineMs * 1000;

    stats.delivered++;
    if (!deadlineMet) stats.deadlineMisses++;
    if (endToEndUs > stats.longestEndToEndUs) stats.longestEndToEndUs = endToEndUs;

    if (deliveriesRecorded < MAX_DELIVERIES_RECORDED) {
      deliveredMessageNumbers[deliveriesRecorded] = message.id;
      deliveredMessageTypes[deliveriesRecorded] = message.type;
      deliveriesRecorded++;
    }

    LogRecord record = newLogRecord(LOG_MESSAGE_DELIVERED, FROM_DOOR_MOTOR, message.id);
    record.loggedAtUs = doneAtUs;
    record.endToEndUs = endToEndUs;
    record.deadlineMs = deadlineMs;
    record.deadlineMet = deadlineMet;
    record.messageType = message.type;
    record.doorAction = action;
    addToLog(record);
  }
}


// ---------------------------------------------------------------------------
// Test routine (prio 6)
// Not part of the elevator itself - it just generates events at exact times.
// ---------------------------------------------------------------------------
static void sendTestObstructionPulse() {
  digitalWrite(TEST_PULSE_OUTPUT_PIN, LOW);    // falling edge -> onObstructionDetected
  delayMicroseconds(20);
  digitalWrite(TEST_PULSE_OUTPUT_PIN, HIGH);
}

// The planned test, worked out by planDemoTest() when a test button is pressed.
static const uint32_t MAX_DEMO_EVENTS = DEMO_DOOR_CYCLES * 2;
static uint32_t demoEventMs[MAX_DEMO_EVENTS];   // obstruction (modes 1, 2) or burst start (modes 3, 4), ms after time zero
static uint32_t demoEventCount = 0;

// Runs the door rules ahead of time, one DoorStatus step (50 ms) at a time, to find when
// to make each obstruction and when the door finishes its last cycle. In each cycle the
// first DEMO_OBSTRUCTIONS_PER_CYCLE closings get one obstruction, about 0.3 s in and always
// 15 ms after a TripPlanner release (the Part 1 worst case). The closing after that is left
// alone, so the door closes fully and the cycle can finish.
// It assumes each alert reaches the door before the next DoorStatus step, 50 ms later.
// The alert takes about 10 ms (26 ms with the FIFO link), so this holds.
static void planDemoTest() {
  // bursts start 20 ms after a TripPlanner release with the urgent message 4 ms later;
  // obstructions land 15 ms after a release
  const uint32_t eventOffsetMs = currentTest->scriptedMessages ? MESSAGE_BURST_OFFSET_MS : TEST_OBSTRUCTION_OFFSET_MS;
  const uint32_t obstructionAfterEventMs = currentTest->scriptedMessages ? BURST_URGENT_AT_MS : 0;
  demoEventCount = 0;

  Door plannedDoor = { DOOR_OPEN, DOOR_OPEN_ANGLE, 0 };
  uint32_t cyclesDone = 0, obstructionsThisCycle = 0;
  bool closedThisCycle = false;
  int64_t obstructionMs = -1;   // planned obstruction that hasn't reached the door yet

  for (uint32_t stepMs = 0; stepMs < 600000; stepMs += DOOR_STATUS_PERIOD_MS) {
    // an obstruction since the last step stops a closing door and sends it back open
    if (obstructionMs >= 0 && obstructionMs < (int64_t)stepMs) {
      if (plannedDoor.phase == DOOR_CLOSING) plannedDoor.phase = DOOR_OPENING;
      obstructionMs = -1;
    }

    DoorPhase before = plannedDoor.phase;
    advanceDoor(plannedDoor);

    if (before == DOOR_OPEN && plannedDoor.phase == DOOR_CLOSING &&
        obstructionsThisCycle < DEMO_OBSTRUCTIONS_PER_CYCLE) {
      // the first TripPlanner release at least 0.3 s into this closing, plus the offset
      uint32_t earliestMs = stepMs + DEMO_OBSTRUCTION_INTO_CLOSING_MS;
      uint32_t releaseMs = (earliestMs + TRIP_PLANNER_PERIOD_MS - 1) / TRIP_PLANNER_PERIOD_MS * TRIP_PLANNER_PERIOD_MS;
      demoEventMs[demoEventCount++] = releaseMs + eventOffsetMs;
      obstructionMs = releaseMs + eventOffsetMs + obstructionAfterEventMs;
      obstructionsThisCycle++;
    }
    if (before == DOOR_CLOSING && plannedDoor.phase == DOOR_CLOSED) closedThisCycle = true;
    if (before == DOOR_OPENING && plannedDoor.phase == DOOR_OPEN && closedThisCycle) {
      cyclesDone++;
      closedThisCycle = false;
      obstructionsThisCycle = 0;
      if (cyclesDone == DEMO_DOOR_CYCLES) {
        // end at the next TripPlanner release, so every job in the test is a whole one
        testRunMs = (stepMs / TRIP_PLANNER_PERIOD_MS + 1) * TRIP_PLANNER_PERIOD_MS;
        break;
      }
    }
  }
  testRunUs = (int64_t)testRunMs * 1000;
}

// Called when a test button is pressed: plans the test, sets time zero and resets the door and the results.
static void startTheTest(uint32_t testIndex) {
  portENTER_CRITICAL(&timeZeroLock);
  testStarted = false;
  portEXIT_CRITICAL(&timeZeroLock);
  vTaskDelay(millisecondsToTicks(DEMO_START_MARGIN_MS));   // let an alert that is already on the link arrive
  currentTest = &TEST_MODES[testIndex];
  planDemoTest();

  // Print the header before the test. In the stress test LoggerTask gets almost no CPU time,
  // so otherwise nothing would show until the test is over.
  testHeaderPending = true;
  while (testHeaderPending) vTaskDelay(millisecondsToTicks(10));

  // time zero: the first TripPlanner release at least DEMO_START_MARGIN_MS from now
  TickType_t period = millisecondsToTicks(TRIP_PLANNER_PERIOD_MS);
  int32_t ticksFromSchedule = (int32_t)(xTaskGetTickCount() - scheduleStartTick);
  if (ticksFromSchedule < 0) ticksFromSchedule = 0;   // pressed before the tasks had started
  ticksFromSchedule += millisecondsToTicks(DEMO_START_MARGIN_MS);
  TickType_t newStartTick = scheduleStartTick + (ticksFromSchedule / period + 1) * period;

  // the door goes back to fully open and stays there until time zero
  xSemaphoreTake(doorLock, portMAX_DELAY);
  door = { DOOR_OPEN, DOOR_OPEN_ANGLE, 0 };
  doorServo.write(door.angle);
  digitalWrite(DOOR_OPEN_LED_PIN, HIGH);
  digitalWrite(DOOR_CLOSING_LED_PIN, LOW);
  digitalWrite(OBSTRUCTION_LED_PIN, LOW);
  xSemaphoreGive(doorLock);

  // forget everything from before the test (button presses while waiting)
  xQueueReset(logQueue);
  portENTER_CRITICAL(&sharedCountersLock);
  nextMessageNumber = 0;
  pendingFloorCalls = 0;
  droppedLogRecords = 0;
  portEXIT_CRITICAL(&sharedCountersLock);
  doorStatusStats = {};
  tripPlannerStats = {};
  obstructionStats = {};
  urgentStats = {};
  routineStats = {};
  deliveriesRecorded = 0;
  doorFullCloses = 0;
  doorCyclesCompleted = 0;
  doorReopens = 0;
  doorClosedThisCycle = false;

  portENTER_CRITICAL(&timeZeroLock);
  testStartTick = newStartTick;
  testStartTimeUs = scheduleStartTimeUs + (int64_t)(newStartTick - scheduleStartTick) * MICROSECONDS_PER_TICK;
  testStarted = true;
  portEXIT_CRITICAL(&timeZeroLock);
  summaryPrinted = false;
}

static void TestRoutineTask(void*) {
  for (;;) {
    uint32_t testIndex;
    xTaskNotifyWait(0, 0xFFFFFFFF, &testIndex, portMAX_DELAY);   // wait for a test button
    startTheTest(testIndex);

    for (uint32_t i = 0; i < demoEventCount; i++) {
      TickType_t eventTick = testStartTick + millisecondsToTicks(demoEventMs[i]);
      waitUntilTick(eventTick);
      if (currentTest->scriptedMessages) {
        // Part 3 burst: routine at +0, routine at +2, urgent (through the obstruction pin) at +4 ms
        sendMessage(FROM_TEST_ROUTINE, ROUTINE_MESSAGE, microsSinceStart(), 0);

        waitUntilTick(eventTick + millisecondsToTicks(2));
        sendMessage(FROM_TEST_ROUTINE, ROUTINE_MESSAGE, microsSinceStart(), 0);

        waitUntilTick(eventTick + millisecondsToTicks(BURST_URGENT_AT_MS));
      }
      // Part 2 has only this: an obstruction 15 ms after a TripPlanner release, while the door is closing
      sendTestObstructionPulse();
    }

    // Test buttons pressed during a test are ignored: forget them once the summary is out.
    while (!summaryPrinted) vTaskDelay(millisecondsToTicks(50));
    xTaskNotifyStateClear(NULL);
  }
}


// ---------------------------------------------------------------------------
// LoggerTask (every 200 ms, prio 1) + end of run summary
// NOTE: tools/parse_log.py depends on these exact print formats. If you change them, change the parser too.
// ---------------------------------------------------------------------------
static const char* messageTypeLabel(MessageType type) {
  return type == URGENT_MESSAGE ? "URGENT" : "ROUTINE";
}

// Every log line starts the same way: when, which task, which job or message, what happened.
// Example:   15.126 ms  Obstruction  job 1     STARTED    detected at 15.031 ms, start delay 0.095 ms
static void printLineStart(const LogRecord& record, const char* numberKind, const char* whatHappened) {
  Serial.printf("%10.3f ms  %-12s %s %-5lu %-10s ", record.loggedAtUs / 1000.0, SOURCE_LABEL[record.source],
                numberKind, (unsigned long)record.id, whatHappened);
}

static void printLogRecord(const LogRecord& record) {
  double startedFromMs = record.startedFromUs / 1000.0;
  double sinceStartedFromMs = (record.loggedAtUs - record.startedFromUs) / 1000.0;

  switch (record.event) {
    case LOG_JOB_START:
      printLineStart(record, "job", "STARTED");
      Serial.printf("%s at %.3f ms, start delay %.3f ms\n",
                    record.source == FROM_OBSTRUCTION ? "detected" : "released", startedFromMs, sinceStartedFromMs);
      break;

    case LOG_WORK_CHUNK_DONE:
      printLineStart(record, "job", "WORKING");
      Serial.printf("part %u of %u done (%lu ms each), job still running\n",
                    (unsigned)record.chunkNumber, (unsigned)record.chunkCount, (unsigned long)WORK_CHUNK_MS);
      break;

    case LOG_JOB_FINISH:
      printLineStart(record, "job", "FINISHED");
      if (record.deadlineMs > 0) {
        Serial.printf("response %.3f ms, deadline %lu ms: %s\n", sinceStartedFromMs,
                      (unsigned long)record.deadlineMs, record.deadlineMet ? "MET" : "MISSED");
      } else {
        Serial.printf("alert queued %.3f ms after detection (the %lu ms deadline is checked when the door motor acts)\n",
                      sinceStartedFromMs, (unsigned long)URGENT_DEADLINE_MS);
      }
      break;

    case LOG_MESSAGE_CREATED:
      printLineStart(record, "msg", "CREATED");
      if (record.messageType == URGENT_MESSAGE) {
        Serial.printf("URGENT stop-door alert, obstruction detected at %.3f ms\n", startedFromMs);
      } else {
        Serial.printf("ROUTINE status message, event at %.3f ms\n", startedFromMs);
      }
      break;

    case LOG_MESSAGE_PICKED_BY_LINK:
      printLineStart(record, "msg", "SENDING");
      Serial.printf("%s, chosen when waiting: %u urgent, %u routine\n", messageTypeLabel(record.messageType),
                    (unsigned)record.urgentWaiting, (unsigned)record.routineWaiting);
      break;

    case LOG_TRANSMISSION_DONE:
      printLineStart(record, "msg", "SENT");
      Serial.printf("%.3f ms transmission finished\n", LINK_TRANSMISSION_US / 1000.0);
      break;

    case LOG_MESSAGE_DELIVERED: {
      const char* actionLabel;
      if (record.doorAction == STOPPED_AND_REOPENED)      actionLabel = "door stopped and reopened";
      else if (record.doorAction == STATUS_LIGHT_UPDATED) actionLabel = "status light updated";
      else                                                actionLabel = "none (door was not closing)";

      printLineStart(record, "msg", "HANDLED");
      Serial.printf("%s, end-to-end %.3f ms, deadline %lu ms: %s, door action: %s\n",
                    messageTypeLabel(record.messageType), record.endToEndUs / 1000.0,
                    (unsigned long)record.deadlineMs, record.deadlineMet ? "MET" : "MISSED", actionLabel);
      break;
    }

    case LOG_FLOOR_CALLS_PICKED_UP:
      printLineStart(record, "job", "FLOOR CALL");
      Serial.printf("picked up %u floor call(s); oldest pressed at %.3f ms, waited %.3f ms\n",
                    (unsigned)record.floorCallCount, startedFromMs, sinceStartedFromMs);
      break;
  }
}

static void printWaitingLogRecords() {
  LogRecord record;
  while (xQueueReceive(logQueue, &record, 0) == pdTRUE) {
    printLogRecord(record);
  }
}

static void printTaskSummary(const char* taskName, const JobStats& stats, uint32_t deadlineMs) {
  // a job that was released but never finished also counts as a miss
  uint32_t unfinishedJobs = stats.released - stats.finished;
  Serial.printf("  %-12s jobs released: %-4lu finished: %-4lu longest response: %8.3f ms  deadline: %3lu ms  deadline misses: %lu\n",
                taskName, (unsigned long)stats.released, (unsigned long)stats.finished,
                stats.longestResponseUs / 1000.0, (unsigned long)deadlineMs,
                (unsigned long)(stats.deadlineMisses + unfinishedJobs));
}

static void printSummary() {
  Serial.println();
  Serial.println("================ SUMMARY ================");
  Serial.printf("Test mode %d (%s) | link rule: %s | TripPlanner work: %lu ms per job | test length: %lu ms\n",
                currentTest->number, currentTest->name, currentTest->linkPolicy == LINK_POLICY_FIFO ? "FIFO" : "URGENT-FIRST",
                (unsigned long)currentTest->tripPlannerWorkMs, (unsigned long)testRunMs);

  if (!currentTest->scriptedMessages) {
    Serial.println("Tasks (response = finish - release; a job not finished by the end counts as a miss):");
    printTaskSummary("DoorStatus", doorStatusStats, DOOR_STATUS_PERIOD_MS);
    printTaskSummary("TripPlanner", tripPlannerStats, TRIP_PLANNER_PERIOD_MS);
    Serial.printf("  %-12s obstructions: %-4lu longest time from detection to alert queued: %.3f ms (no deadline of its own)\n",
                  "Obstruction", (unsigned long)obstructionStats.released, obstructionStats.longestResponseUs / 1000.0);
  }

  // urgent messages that never arrived count as misses too
  uint32_t urgentNotDelivered = urgentStats.created - urgentStats.delivered;
  Serial.println("Messages (end-to-end = door motor done - event):");
  Serial.printf("  %-12s created: %-4lu handled: %-4lu longest end-to-end: %8.3f ms  deadline: %3lu ms  deadline misses: %lu (%lu never handled)\n",
                "URGENT", (unsigned long)urgentStats.created, (unsigned long)urgentStats.delivered,
                urgentStats.longestEndToEndUs / 1000.0, (unsigned long)URGENT_DEADLINE_MS,
                (unsigned long)(urgentStats.deadlineMisses + urgentNotDelivered),
                (unsigned long)urgentNotDelivered);
  Serial.printf("  %-12s created: %-4lu handled: %-4lu longest end-to-end: %8.3f ms  deadline: %3lu ms (reported only)  over deadline: %lu\n",
                "ROUTINE", (unsigned long)routineStats.created, (unsigned long)routineStats.delivered,
                routineStats.longestEndToEndUs / 1000.0, (unsigned long)ROUTINE_DEADLINE_MS,
                (unsigned long)routineStats.deadlineMisses);

  Serial.printf("Order the first %d messages were handled in (U = urgent, R = routine, number = msg number):\n  ",
                MAX_DELIVERIES_RECORDED);
  for (int i = 0; i < deliveriesRecorded; i++) {
    Serial.printf("%c%lu ", deliveredMessageTypes[i] == URGENT_MESSAGE ? 'U' : 'R',
                  (unsigned long)deliveredMessageNumbers[i]);
  }
  Serial.println();
  Serial.printf("Door during the test: %lu full cycles (planned %lu), closed fully %lu times, stopped and reopened %lu times\n",
                (unsigned long)doorCyclesCompleted, (unsigned long)DEMO_DOOR_CYCLES,
                (unsigned long)doorFullCloses, (unsigned long)doorReopens);
  Serial.printf("Log records dropped (must be 0, otherwise the log is incomplete): %lu\n", (unsigned long)droppedLogRecords);
  Serial.println("=========================================");
}

// Printed by LoggerTask when a test button is pressed, before the first log line of the test.
static void printTestHeader() {
  Serial.println();
  Serial.printf("=== Test %d button pressed: the test is starting ===\n", currentTest->number);
  Serial.printf("Test mode %d: %s\n", currentTest->number, currentTest->name);
  Serial.printf("Link rule: %s | TripPlanner work: %lu ms per job | DoorStatus work: %lu ms per job\n",
                currentTest->linkPolicy == LINK_POLICY_FIFO ? "FIFO" : "URGENT-FIRST",
                (unsigned long)currentTest->tripPlannerWorkMs, (unsigned long)DOOR_STATUS_WORK_MS);
  Serial.printf("FreeRTOS tick rate: %d Hz (1 tick = %lld us = %.3f ms) | CPU: %lu MHz | calibration: %lu loop passes per ms\n",
                configTICK_RATE_HZ, MICROSECONDS_PER_TICK, MICROSECONDS_PER_TICK / 1000.0,
                (unsigned long)getCpuFrequencyMhz(), (unsigned long)iterationsPerMillisecond);
  Serial.printf("Link transmission: %.3f ms per message | urgent deadline: %lu ms | test length: %lu ms, plus %lu ms for the last jobs to finish\n",
                LINK_TRANSMISSION_US / 1000.0, (unsigned long)URGENT_DEADLINE_MS,
                (unsigned long)testRunMs, (unsigned long)DRAIN_TIME_MS);
  Serial.printf("Demo: %lu full door cycles, at most %lu obstructions per cycle, each about %lu ms into a closing\n",
                (unsigned long)DEMO_DOOR_CYCLES, (unsigned long)DEMO_OBSTRUCTIONS_PER_CYCLE,
                (unsigned long)DEMO_OBSTRUCTION_INTO_CLOSING_MS);
  Serial.printf("Planned %s at (ms after time zero):", currentTest->scriptedMessages ? "message bursts" : "obstructions");
  for (uint32_t i = 0; i < demoEventCount; i++) Serial.printf(" %lu", (unsigned long)demoEventMs[i]);
  Serial.println();
  Serial.println("How to read the log:");
  Serial.println("  - Every time is in milliseconds (ms) since time zero (T0), the first TripPlanner release at least 50 ms after the button press.");
  Serial.println("  - \"job N\" is the Nth job of that task. \"msg N\" is message number N, the same from CREATED to HANDLED.");
  Serial.println("  - start delay = start - release, response = finish - release, end-to-end = door motor done - event.");
  Serial.println();
  Serial.printf("%13s  %-12s %-9s %s\n", "time", "task", "job/msg", "what happened");
}

static void LoggerTask(void*) {
  TickType_t releaseTick = xTaskGetTickCount();

  for (;;) {
    if (testHeaderPending) {
      printTestHeader();
      xQueueReset(logQueue);        // records from before the test don't belong under this header
      testHeaderPending = false;
    }
    printWaitingLogRecords();

    if (!summaryPrinted && testStarted && microsSinceStart() >= testRunUs + (int64_t)DRAIN_TIME_MS * 1000) {
      printWaitingLogRecords();
      printSummary();
      Serial.println("Test finished. Press a test button (1 to 4) to run another test.");
      summaryPrinted = true;
    }

    vTaskDelayUntil(&releaseTick, millisecondsToTicks(LOGGER_PERIOD_MS));
  }
}


// ---------------------------------------------------------------------------
// setup / loop
// ---------------------------------------------------------------------------
void setup() {
  Serial.setTxBufferSize(8192);
  Serial.begin(921600);   // demo: 8x the usual 115200, so the long log keeps up with the door
  delay(200);

  // inputs
  pinMode(OBSTRUCTION_BUTTON_PIN, INPUT_PULLUP);
  pinMode(FLOOR_CALL_BUTTON_PIN, INPUT_PULLUP);
  for (int i = 0; i < TEST_COUNT; i++) pinMode(TEST_BUTTON_PINS[i], INPUT_PULLUP);
  pinMode(TEST_PULSE_INPUT_PIN, INPUT_PULLUP);

  // outputs
  pinMode(TEST_PULSE_OUTPUT_PIN, OUTPUT);
  digitalWrite(TEST_PULSE_OUTPUT_PIN, HIGH);
  pinMode(DOOR_OPEN_LED_PIN, OUTPUT);
  pinMode(DOOR_CLOSING_LED_PIN, OUTPUT);
  pinMode(OBSTRUCTION_LED_PIN, OUTPUT);
  pinMode(TRIP_PLANNER_LED_PIN, OUTPUT);

  doorServo.setPeriodHertz(50);
  doorServo.attach(DOOR_SERVO_PIN, 500, 2400);
  doorServo.write(door.angle);

  logQueue = xQueueCreate(1024, sizeof(LogRecord));
  urgentQueue = xQueueCreate(16, sizeof(Message));
  routineQueue = xQueueCreate(16, sizeof(Message));
  deliveryQueue = xQueueCreate(16, sizeof(Message));
  messagesWaiting = xSemaphoreCreateCounting(64, 0);
  doorLock = xSemaphoreCreateMutex();

  esp_timer_create_args_t timerSettings = {};
  timerSettings.callback = &onTransmissionFinished;
  timerSettings.name = "link_transmission";
  esp_timer_create(&timerSettings, &transmissionTimer);

  measureBusyWorkSpeed();

  // Line time zero up with a tick boundary so the tick-based release times
  // and the microsecond timer agree with each other.
  TickType_t currentTick = xTaskGetTickCount();
  while (xTaskGetTickCount() == currentTick) { }
  int64_t tickBoundaryUs = esp_timer_get_time();
  scheduleStartTick = currentTick + 1 + millisecondsToTicks(START_DELAY_MS);
  scheduleStartTimeUs = tickBoundaryUs + (int64_t)START_DELAY_MS * 1000;
  testStartTick = scheduleStartTick;          // a test button moves time zero later
  testStartTimeUs = scheduleStartTimeUs;
  planDemoTest();   // only for the test length printed below

  Serial.println();
  Serial.println("=== WIF3008 Elevator door control - FreeRTOS on ESP32-C3 (demo) ===");
  Serial.println("Press a test button to run that test:");
  for (int i = 0; i < TEST_COUNT; i++) Serial.printf("  %d = %s\n", TEST_MODES[i].number, TEST_MODES[i].name);
  Serial.printf("Each test is %lu full door cycles: %.1f s plus %.1f s to finish.\n",
                (unsigned long)DEMO_DOOR_CYCLES, testRunMs / 1000.0, DRAIN_TIME_MS / 1000.0);
  Serial.println("Until then the door keeps cycling and the other buttons work, but nothing is measured.");

  xTaskCreate(LoggerTask, "Logger", 4096, nullptr, PRIORITY_LOGGER, nullptr);
  xTaskCreate(DoorMotorTask, "DoorMotor", 4096, nullptr, PRIORITY_DOOR_MOTOR, nullptr);
  xTaskCreate(LinkTask, "Link", 4096, nullptr, PRIORITY_LINK, &linkTaskHandle);
  xTaskCreate(ObstructionTask, "Obstruction", 4096, nullptr, PRIORITY_OBSTRUCTION, &obstructionTaskHandle);
  xTaskCreate(DoorStatusTask, "DoorStatus", 4096, nullptr, PRIORITY_DOOR_STATUS, nullptr);
  xTaskCreate(TripPlannerTask, "TripPlanner", 4096, nullptr, PRIORITY_TRIP_PLANNER, nullptr);
  xTaskCreate(TestRoutineTask, "TestRoutine", 4096, nullptr, PRIORITY_TEST_ROUTINE, &testRoutineTaskHandle);

  attachInterrupt(digitalPinToInterrupt(OBSTRUCTION_BUTTON_PIN), onObstructionDetected, FALLING);
  attachInterrupt(digitalPinToInterrupt(TEST_PULSE_INPUT_PIN), onObstructionDetected, FALLING);
  attachInterrupt(digitalPinToInterrupt(FLOOR_CALL_BUTTON_PIN), onFloorCallPressed, FALLING);
  for (int i = 0; i < TEST_COUNT; i++) {
    attachInterruptArg(digitalPinToInterrupt(TEST_BUTTON_PINS[i]), onTestButtonPressed, (void*)(uintptr_t)i, FALLING);
  }
}

void loop() {
  // Arduino's loop task (priority 1) would otherwise spin here forever, taking CPU
  // time from LoggerTask and blocking the idle task. NULL = delete this task itself.
  vTaskDelete(NULL);
}
