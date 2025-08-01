use embedded_hal_async::i2c::I2c;
use pwm_pca9685::{Address, Pca9685};

/// Represent the ruddervators of the plane.
pub struct Ruddervators<I2C: I2c> {
    controller: Pca9685<I2C>,
    left: u16,
    right: u16,
}

pub enum Rudder {
    Left,
    Right,
}

#[derive(Debug)]
pub enum SetPitchYawError {
    NegativeAngle,
}

#[derive(Debug)]
pub enum RudderVatorsNewError<E> {
    PCA9685InstanceCreationFailed(pwm_pca9685::Error<E>),
}

impl<I2C: I2c> Ruddervators<I2C> {
    /// Create a new instance of [`Ruddervators`] from a [`Pca9685`]. It take the ownership
    /// of the given [`Pca9685`].
    ///
    /// # Arguments
    ///
    /// * `i2c` - The [`I2c`] peripheral to use.
    ///
    pub async fn new(i2c: I2C) -> Result<Self, RudderVatorsNewError<I2C::Error>> {
        let mut controller = Pca9685::new(i2c, Address::default())
            .map_err(RudderVatorsNewError::PCA9685InstanceCreationFailed)?;

        controller.set_prescale(121).await.unwrap(); // 50Hz signal.
        controller.enable().await.unwrap();

        Ok(Self {
            controller,
            left: 90,
            right: 90,
        })
    }

    pub fn destroy(self) -> I2C {
        self.controller.destroy()
    }

    /// Set the angle of a rudder.
    ///
    /// # Arguments
    ///
    /// * `rudder` - The rudder to rotate.
    /// * `angle` - The angle of the given [`rudder`](rudder) in degrees.
    ///
    pub async fn set_angle(&mut self, rudder: Rudder, angle: u16) {
        let (channel, angle) = match rudder {
            Rudder::Left => {
                self.left = 180 - angle;
                (pwm_pca9685::Channel::C1, self.left)
            }
            Rudder::Right => {
                self.right = angle;
                (pwm_pca9685::Channel::C2, self.right)
            }
        };

        let value = (4095.0 * ((angle as f32 / 180.0 + 1.0) / 20.0)) as u16;
        self.controller
            .set_channel_on_off(channel, 0, value)
            .await
            .unwrap();
    }

    pub async fn set_pitch_yaw(&mut self, pitch: i16, yaw: i16) -> Result<(), SetPitchYawError> {
        let l = u16::try_from((90_i16 + pitch + yaw).clamp(0, 180))
            .map_err(|_err| SetPitchYawError::NegativeAngle)?;
        let r = u16::try_from((90_i16 + pitch - yaw).clamp(0, 180))
            .map_err(|_err| SetPitchYawError::NegativeAngle)?;

        self.set_angle(Rudder::Left, l).await;
        self.set_angle(Rudder::Right, r).await;

        Ok(())
    }
}
