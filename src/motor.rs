use embedded_hal_async::i2c::I2c;
use pwm_pca9685::{Address, Pca9685};

#[derive(Debug)]
pub enum MotorNewError {
    PCA9685BadAddress,
}

#[derive(Debug)]
pub enum MotorSetThrottleError<E> {
    SetThrottleFailed(pwm_pca9685::Error<E>),
}

#[derive(Debug)]
pub enum MotorCalibrateError<E> {
    SetThrottleError(MotorSetThrottleError<E>),
}

pub struct Motor<I2C: I2c> {
    controller: Pca9685<I2C>,
    trottle: u16,
}

impl<I2C: I2c> Motor<I2C> {
    pub async fn new(i2c: I2C) -> Result<Self, MotorNewError> {
        let mut controller = Pca9685::new(i2c, Address::default())
            .map_err(|_err| MotorNewError::PCA9685BadAddress)?;

        controller.set_prescale(121).await.unwrap(); // 50Hz signal.
        controller.enable().await.unwrap();

        Ok(Self {
            controller,
            trottle: 0,
        })
    }

    /// Set the motor throttle speed.
    ///
    /// # Arguments
    ///
    /// * `value` - The speed of the motor in percent.
    ///
    pub async fn set_throttle(
        &mut self,
        value: u8,
    ) -> Result<(), MotorSetThrottleError<I2C::Error>> {
        let value = (4095.0 * ((value as f32 / 100.0 + 1.0) / 20.0)) as u16;

        self.controller
            .set_channel_on_off(pwm_pca9685::Channel::C0, 0, value)
            .await
            .map_err(MotorSetThrottleError::SetThrottleFailed)?;

        self.trottle = value;

        Ok(())
    }

    /// Calibrate the ESC.
    pub async fn calibrate_esc(&mut self) -> Result<(), MotorCalibrateError<I2C::Error>> {
        self.set_throttle(100)
            .await
            .map_err(MotorCalibrateError::SetThrottleError)?;

        embassy_time::Timer::after(embassy_time::Duration::from_secs(2)).await;

        self.set_throttle(0)
            .await
            .map_err(MotorCalibrateError::SetThrottleError)?;

        embassy_time::Timer::after(embassy_time::Duration::from_secs(2)).await;
        Ok(())
    }

    pub fn destroy(self) -> I2C {
        self.controller.destroy()
    }
}
