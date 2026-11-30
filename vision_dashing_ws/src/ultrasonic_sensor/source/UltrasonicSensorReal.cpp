#include <iostream>
#include <cmath>
extern "C"
{
	#include <wiringPi.h>
}
#include "UltrasonicSensor.h"
#define SpeedOfSound 343.00

UltrasonicSensor::UltrasonicSensor() : Node("ultrasonic_sensor", rclcpp::NodeOptions().use_intra_process_comms(true))
{
	// _ultrasonic_sensor_sub = this->create_subscription<sensor_msgs::msg::Range>("ultrasonic/sonar", 1, std::bind(&UltrasonicSensor::setSensorData, this, std::placeholders::_1));
}

void UltrasonicSensor::setParameters(int trigger, int echo , int timeout)
{
	wiringPiSetupGpio();
	//it allows the calling program to use broadcom GPIO pins numbers directly
	//with no re-mapping.

	this->trigger = trigger; //set TRIG pin

	this->echo = echo; // set ECHO pin

	this->timeout = timeout; // set Timeout

	pinMode( trigger, OUTPUT ); //set TRIG pin as output

	pinMode( echo, INPUT ); //set ECHO pin as output

	//ensure that, initially, the TRIG pin is set low, and give some time to
	// settle the sensor.
	digitalWrite( trigger, LOW );

	delay(500); //delay in milliseconds.

}

// HC-SR04 timing limits. Every wait below is bounded, so a stuck echo line or a
// missing echo can never freeze the node.
static const unsigned int kIdleTimeoutUs = 30000; // echo still high from the previous ping: give up after 30 ms
static const unsigned int kRiseTimeoutUs = 5000;  // echo normally starts <1 ms after the trigger
static const double       kMinRangeM     = 0.03;  // closer than this the HC-SR04 is unreliable
static const double       kMaxRangeM     = 4.0;   // datasheet max; longer echoes are treated as "no echo"
// Longest echo we wait for: max range round trip plus margin.
static const unsigned int kFallTimeoutUs = (unsigned int)(2.0 * kMaxRangeM / SpeedOfSound * 1e6) + 2000;

void UltrasonicSensor::TimeOfTravel()
{
	// Echo high: measure until it falls, bounded by kFallTimeoutUs.
	startTimeUsec = micros();
	while ( digitalRead(echo) == HIGH ) {
		if ((unsigned int)(micros() - startTimeUsec) > kFallTimeoutUs) {   // no echo / out of range
			endTimeUsec = startTimeUsec;
			isValid = false;
			return;
		}
	}
	endTimeUsec = micros();
	isValid = true;
}

bool UltrasonicSensor::isExpired( int timeout, long time ) {
//it checks if the timeout is expired.

isValid = ( micros() - time )/1000.0 < timeout; // same clock as the caller's micros() start time

return isValid;
}


void UltrasonicSensor::setSensorData(const sensor_msgs::msg::Range::SharedPtr r)
{
	_sensorData.radiation_type = r->radiation_type;
	_sensorData.field_of_view = r->field_of_view;
	_sensorData.min_range = r->min_range;
	_sensorData.max_range = r->max_range;
	_sensorData.range = r->range;
}


// One measurement. Returns the distance [m] (NaN if there was no usable echo);
// GetValidity() tells whether it is within the sensor's reliable range.
double UltrasonicSensor::getDistance()
{
	isValid = false;
	distanceMeters = NAN;

	// The echo line must be low before a new ping (a late echo from the previous one
	// would otherwise be measured as a short, wrong distance).
	unsigned int t0 = micros();
	while ( digitalRead(echo) == HIGH ) {
		if ((unsigned int)(micros() - t0) > kIdleTimeoutUs) return distanceMeters;   // echo stuck high
	}

	// >=10 us trigger pulse.
	digitalWrite( trigger, HIGH );
	delayMicroseconds(15);
	digitalWrite( trigger, LOW );

	// Wait for the echo to start (bounded).
	now = micros();
	while ( digitalRead(echo) == LOW ) {
		if ((unsigned int)(micros() - now) > kRiseTimeoutUs) return distanceMeters;  // sensor did not answer
	}

	TimeOfTravel();
	if (!isValid) return distanceMeters;   // no echo within range

	travelTimeUsec = (unsigned int)(endTimeUsec - startTimeUsec);
	distanceMeters = ( (travelTimeUsec/1000000.0)*SpeedOfSound )/2;
	isValid = (distanceMeters >= kMinRangeM && distanceMeters <= kMaxRangeM);
	return distanceMeters;
}


bool UltrasonicSensor::GetValidity() const {

	return isValid;
}


void mean(double& sum,double plus,double minus){

    sum += plus - minus;

}

double EstimatedVelocity(double *distance, double *prev_distance, std::queue<double> *queue_t, bool *flag, double _dt, double *int_z , int n_window) {

	double Z_velocity = 0;

	if( *flag ) {
		*flag = false;
		return 0;
	}
	else {

		double dz = *distance - *prev_distance;
		double vz = dz/_dt;

		//DEBUG:
		//std::cout<<"dz: "<<dz<<std::endl;
		//std::cout<<"vz: "<<vz<<std::endl;
		//std::cout<<"time: "<<_dt<<std::endl;


		//mean for smoothing
		if (queue_t->size() == n_window) {

			mean(*int_z , vz, queue_t->front()); //return the oldest element of the FIFO queue
			queue_t->pop(); //it removes the oldest method.

		}else
            	mean(*int_z,vz,0);

		queue_t->push(vz);
		Z_velocity = *int_z/queue_t->size();
	}

	*prev_distance = *distance;
	return Z_velocity;

}


void KF(double Pred_Xk_1, double Pred_P_k_1,double  Zk, double *Xk, double *Pk,double Q, double R){
/**
Pred_Xk = F * Pred_Xk_1

Pred_Pk = F * Pred_P_k_1 * F^t + Q

Kk = Pred_Pk * H^t(H * Pred_Pk * H^t + R)^(-1)

Xk = Pred_Xk + Kk * (Zk - H * Pred_Xk)

Pk = (I - Kk * H) * Pred_Pk

In this case:

F = [1]

B = [0]

H = [1]

Q = [1e-4]

R = [2,92e-3]

**/

double F = 1;
double H = 1;
//double Q = 1e-4;
//double R = 2.92e-3;


double Pred_Xk = F * Pred_Xk_1;

double Pred_Pk = F * Pred_P_k_1 * F + Q;

double Kk = Pred_Pk * H * ( 1/(H * Pred_Pk * H + R ) );

 *Xk = Pred_Xk + Kk * (Zk - H * Pred_Xk);

 *Pk = (1 - Kk * H) * Pred_Pk;


}
