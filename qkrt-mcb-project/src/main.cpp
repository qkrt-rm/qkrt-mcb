/*
 * Copyright (c) 2020-2021 Queen's Knights Robotics Team <qkrt@engsoc.queensu.ca>
 *
 * This file is part of qkrt-mcb.
 *
 * qkrt-mcb is free software: you can redistribute it and/or modify
 * it under the terms of the GNU General Public License as published by
 * the Free Software Foundation, either version 3 of the License, or
 * (at your option) any later version.
 *
 * qkrt-mcb is distributed in the hope that it will be useful,
 * but WITHOUT ANY WARRANTY; without even the implied warranty of
 * MERCHANTABILITY or FITNESS FOR A PARTICULAR PURPOSE.  See the
 * GNU General Public License for more details.
 *
 * You should have received a copy of the GNU General Public License
 * along with qkrt-mcb.  If not, see <https://www.gnu.org/licenses/>.
 */

#ifdef PLATFORM_HOSTED
/* hosted environment (simulator) includes --------------------------------- */
#include <iostream>

#include "tap/communication/tcp-server/tcp_server.hpp"
#include "tap/motor/motorsim/sim_handler.hpp"
#endif

#include "tap/board/board.hpp"

#include "modm/architecture/interface/delay.hpp"

/* arch includes ------------------------------------------------------------*/
#include "tap/architecture/periodic_timer.hpp"
#include "tap/architecture/profiler.hpp"

/* communication includes ---------------------------------------------------*/
#include "drivers.hpp"
#include "drivers_singleton.hpp"

/* error handling includes --------------------------------------------------*/
#include "tap/errors/create_errors.hpp"

/* control includes ---------------------------------------------------------*/
#include "tap/architecture/clock.hpp"

#include "control/robots/robot.hpp"
#include "control/chassis/ina260_sensor.hpp" 

static constexpr float IMU_SAMPLE_FREQUENCY = 500;
static constexpr float MAHONY_KP = 0.5f;
static constexpr float MAHONY_KI = 0.0;

/* define timers here -------------------------------------------------------*/
tap::arch::PeriodicMilliTimer sendMotorTimeout(2);

// Create instance of a robot object
control::Robot robot(*DoNotUse_getDrivers());
// Create instance for ina260 sensor
sensors::Ina260CurrentSensor ina260Sensor;

// Place any sort of input/output initialization here. For example, place
// serial init stuff here.
static void initializeIo(Drivers *drivers);

// Anything that you would like to be called place here. It will be called
// very frequently. Use PeriodicMilliTimers if you don't want something to be
// called as frequently.
static void updateIo(Drivers *drivers);

int main()
{
#ifdef PLATFORM_HOSTED
    std::cout << "Simulation starting..." << std::endl;
#endif

    /*
     * NOTE: We are using DoNotUse_getDrivers here because in the main
     *      robot loop we must access the singleton drivers to update
     *      IO states and run the scheduler.
     */
    Drivers* drivers = DoNotUse_getDrivers();

    Board::initialize();
    initializeIo(drivers);
    modm::delay_ms(1000);

    robot.initialize();

#ifdef PLATFORM_HOSTED
    tap::motorsim::SimHandler::resetMotorSims();
    // Blocking call, waits until Windows Simulator connects.
    tap::communication::TCPServer::MainServer()->getConnection();
#endif

    while (1)
    {
        // do this as fast as you can
        PROFILE(drivers->profiler, updateIo, (drivers));
        if (sendMotorTimeout.execute())
        {
            PROFILE(drivers->profiler, drivers->bmi088.periodicIMUUpdate, ());
            PROFILE(drivers->profiler, drivers->commandScheduler.run, ());
            PROFILE(drivers->profiler, drivers->djiMotorTxHandler.encodeAndSendCanData, ());
            PROFILE(drivers->profiler, drivers->terminalSerial.update, ());
        }
        modm::delay_us(10);
    }
    return 0;
}

static void initializeIo(Drivers *drivers)
{
    drivers->analog.init();
    drivers->pwm.init();
    drivers->digital.init();
    drivers->leds.init();
    drivers->can.initialize();
    drivers->errorController.init();
    drivers->remote.initialize();
    drivers->bmi088.initialize(IMU_SAMPLE_FREQUENCY, MAHONY_KP, MAHONY_KI);
    drivers->bmi088.setCalibrationSamples(2000);
    drivers->bmi088.requestCalibration();
    // drivers->refSerial.initialize();            //COMMENT FOR UART SERIAL  
    drivers->terminalSerial.initialize();
    drivers->schedulerTerminalHandler.init();
    drivers->djiMotorTerminalSerialHandler.init();
    drivers->visionCoprocessor.initialize();

    //ADDED IN - Review
    // Set up I2C2 for the INA260 current sensor
    using namespace modm::literals;  // lets us write 100_kHz
    using I2c = modm::platform::I2cMaster2;
    I2c::connect<modm::platform::GpioF0::Sda, modm::platform::GpioF1::Scl>();  // route PF0 (SDA) and PF1 (SCL) to I2C2
    I2c::initialize<Board::SystemClock, 100_kHz>();  // start I2C2 at 100 kHz (board max is 400 kHz)
}

static void updateIo(Drivers *drivers)
{
#ifdef PLATFORM_HOSTED
    tap::motorsim::SimHandler::updateSims();
#endif
    drivers->canRxHandler.pollCanData();        
    // drivers->refSerial.updateSerial();          //COMMENT FOR UART SERIAL

    //ADDED IN - Review
    // INA260 current sensor print test
    ina260Sensor.update();
    drivers->logger.printf("conn=%d | I=%.1f mA | V=%.1f mV\n",
        ina260Sensor.isConnected(),
        static_cast<double>(ina260Sensor.getCurrentMa()),
        static_cast<double>(ina260Sensor.getVoltageMv()));
    drivers->logger.delay(500);
    //ADDED IN - Review  

    drivers->remote.read();                     
    drivers->bmi088.read();                     
    drivers->visionCoprocessor.updateSerial();     
    drivers->visionCoprocessor.sendData();          
}
