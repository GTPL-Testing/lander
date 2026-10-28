//! Sensor drivers and the adapter to the existing flight-core data model.
//!
//! Each device module follows: constants, configuration, sample, error, driver.
//! Construct drivers with `new(bus, config)`. Board-specific wiring and timing
//! are separate from device settings; suites assemble `monoprop_common::SensorData`.

pub mod ak09918;
pub mod bmi323;
pub mod board;
pub mod m10;
pub mod gps;
mod suite;
pub mod vl53l1;

// Keep the existing sensors::* import paths available to firmware callers.
pub use ak09918::{
    AK09918_COMPANY_ID, AK09918_DEVICE_ID, AK09918_I2C_ADDRESS, Ak09918, Ak09918Config,
    Ak09918Error, Ak09918Rate, Ak09918Sample,
};
pub use bmi323::{
    BMI323_ACC_CONF_REG, BMI323_ACCEL_X_REG, BMI323_CHIP_ID, BMI323_CHIP_ID_REG,
    BMI323_GYRO_CONF_REG, BMI323_GYRO_X_REG, BMI323_SPI_READ_BIT, BMI323_STATUS_REG,
    BMI323_TEMP_REG, Bmi323, Bmi323Config, Bmi323Error, Bmi323Sample,
};
pub use board::{
    Ak09918I2cDiagnostics, I2cBusClearOutcome, I2cBusClearReport, MONOPROP_IMU_SPI_BAUD_HZ,
    MonopropImuSpi, MonopropLidarI2c, MonopropMagnetometerI2c, clear_ak09918_i2c_bus,
    diagnose_ak09918_i2c, monoprop_ak09918_i2c, monoprop_bmi323_spi, monoprop_vl53l1_i2c,
    monoprop_vl53l1_i2c_with_speed, power_cycle_lidar_xshut, recover_ak09918_i2c,
    recover_vl53l1_i2c,
};
pub use suite::{Bmi323Sensors, MonopropSensors, NullSensors, SensorSuite};
pub use vl53l1::VL53L1_I2C_ADDRESS as MONOPROP_LIDAR_I2C_ADDRESS;
pub use vl53l1::{
    VL53L1_BOOT_STATE_REG, VL53L1_DEFAULT_CONFIG, VL53L1_EXPECTED_MODEL_ID,
    VL53L1_GPIO_HV_PAD_CTRL_REG, VL53L1_GPIO_STATUS_REG, VL53L1_I2C_ADDRESS,
    VL53L1_INTERRUPT_CLEAR_REG, VL53L1_MODE_START_REG, VL53L1_MODEL_ID_REG,
    VL53L1_PAD_I2C_HV_CONFIG_REG, VL53L1_PAD_I2C_HV_EXTSUP_CONFIG_REG, VL53L1_RANGE_MM_REG,
    VL53L1_RANGE_STATUS_REG, VL53L1_START_RANGING, VL53L1_VHV_CONFIG_INIT_REG,
    VL53L1_VHV_CONFIG_TIMEOUT_REG, Vl53l1, Vl53l1Config, Vl53l1Error, Vl53l1Sample,
};
