#include <AgileStateMachine.h>
#include <EasySensor.h>
#include <jled.h>



#define _SENSORS_COUNT 5
#define _ERROR_FLUCTUATION 10
#define _ERROR_DELTA 3

#define _PIN_ACTION 4
#define _PIN_LIGHT_BASEMENT 3



static const int _PIN_LEDS[_SENSORS_COUNT]{11, 10, 9, 6, 5};
static const int _WORKING_INDEXES[3]{0, 1, 3};



static StateMachine _fsm;

static EasySensor _sensors[_SENSORS_COUNT]{
	{0, SENSOR_GENERIC, FILTER_AVERAGE},
	{1, SENSOR_GENERIC, FILTER_AVERAGE},
	{2, SENSOR_GENERIC, FILTER_AVERAGE},
	{3, SENSOR_GENERIC, FILTER_AVERAGE},
	{4, SENSOR_GENERIC, FILTER_AVERAGE}};


static int _values[_SENSORS_COUNT]{};
static int _deltaValues[_SENSORS_COUNT]{};

static JLed _leds[_SENSORS_COUNT] = {
	JLed(_PIN_LEDS[0]).Off().Forever(),
	JLed(_PIN_LEDS[1]).Off().Forever(),
	JLed(_PIN_LEDS[2]).Off().Forever(),
	JLed(_PIN_LEDS[3]).Off().Forever(),
	JLed(_PIN_LEDS[4]).Off().Forever()
};

static JLed _ledBasement = JLed(_PIN_LIGHT_BASEMENT).Off().Forever();



static void _readValues()
{
	for(int i = 0; i < _SENSORS_COUNT; i++){
		_deltaValues[i] = _values[i];
		_sensors[i].update();
		_values[i] = static_cast<int>(_sensors[i].read());
		_deltaValues[i] = abs(_values[i] - _deltaValues[i]);
	}
}



static bool _isConnected(int index)
{
	if(index < 0 || index >= _SENSORS_COUNT){
		return false;
	}

	if(_deltaValues[index] >= _ERROR_DELTA){
		return false;
	}

	return abs(_values[index]) > _ERROR_FLUCTUATION;
}

static bool _isAllConnected()
{
	for(int i = 0; i < sizeof(_WORKING_INDEXES) / sizeof(_WORKING_INDEXES[0]); i++){
		if(!_isConnected(_WORKING_INDEXES[i])){
			return false;
		}
	}

	return true;
}

static bool _isAnyNotConnected()
{
	return !_isAllConnected();
}

static bool _isAllNotConnected()
{
	for(int i = 0; i < sizeof(_WORKING_INDEXES) / sizeof(_WORKING_INDEXES[0]); i++){
		if(_isConnected(_WORKING_INDEXES[i])){
			return false;
		}
	}

	return true;
}

static bool _checkActionCondition()
{
	const bool first = (_values[_WORKING_INDEXES[0]] > _values[_WORKING_INDEXES[1]]) && (_values[_WORKING_INDEXES[1]] < _values[_WORKING_INDEXES[2]]);
	// const bool second = (_values[3] > _values[2]) && (_values[3] < _values[4]);

	return first;
}

static bool _failedCheckAction()
{
	return !_checkActionCondition();
}



static void _updateLeds()
{
	for(int i = 0; i < _SENSORS_COUNT; i++){
		// digitalWrite(_PIN_LEDS[i], _isConnected(i));
		if(_isConnected(i)){
			_leds[i] = JLed(_PIN_LEDS[i]).On().Forever();
		}else{
			_leds[i] = JLed(_PIN_LEDS[i]).Off().Forever();
		}
	}

	_ledBasement = JLed(_PIN_LIGHT_BASEMENT).Off().Forever();
}



// Define "on leaving" callback functions
static void _onLeaving()
{
	Serial.print(F("Leaving state: "));
	Serial.println(_fsm.getActiveStateName());
}

// Define "on entering" callback functions (just a message in this example)
static void _onEntering()
{
	Serial.print(F("Entered state: "));
	Serial.println(_fsm.getActiveStateName());
}

static void _onLeavingAction()
{
	_onLeaving();

	digitalWrite(_PIN_ACTION, 0);
}

// Define "on entering" callback functions (just a message in this example)
static void _onEnteringAction()
{
	_onEntering();

	srand(millis());

	digitalWrite(_PIN_ACTION, 1);
	delay(300);
	digitalWrite(_PIN_ACTION, 0);

	for(int i = 0; i < _SENSORS_COUNT; i++){
		_leds[i] = JLed(_PIN_LEDS[i]).Breathe(random(300, 2000)).DelayBefore(random(0, 700)).Forever();
	}

	_ledBasement = JLed(_PIN_LIGHT_BASEMENT).Breathe(random(300, 2000)).Forever();
}

static void _onRunFinished()
{
	_readValues();
	//process LEDs
	for(auto& l : _leds){
		l.Update();
	}
	_ledBasement.Update();

	for(auto& v : _values){
		Serial.print(v);
		Serial.print(",");
	}
	Serial.println();
}

static void _onRun()
{
	_onRunFinished();
	_updateLeds();
}




static void _setupFsm()
{
	State* stWaiting = _fsm.addState("WAITING", _onEntering, _onLeaving, _onRun);
	State* stStabilizing = _fsm.addState("STABILIZING", _onEntering, _onLeaving, _onRun);
	State* stChecking = _fsm.addState("CHECKING", _onEntering, _onLeaving, _onRun);
	State* stAction = _fsm.addState("ACTION", _onEnteringAction, _onLeavingAction, _onRunFinished);
	State* stActionFinished = _fsm.addState("ACTION_FINISHED", _onEntering, _onLeaving, _onRunFinished);

	stWaiting->addTransition(stStabilizing, _isAllConnected);
	stStabilizing->addTransition(stWaiting, _isAnyNotConnected);
	stStabilizing->addTransition(stChecking, 300);
	stChecking->addTransition(stAction, _checkActionCondition);
	stChecking->addTransition(stWaiting, _failedCheckAction);
	stAction->addTransition(stActionFinished, 300);
	stActionFinished->addTransition(stWaiting, _isAllNotConnected);

	// Add actions to state they only work after first execute onEnter  so on all next ticks not on the first
	// Start the Machine State
	_fsm.setInitialState(stWaiting);
	_fsm.start();
}



void setup()
{
	Serial.begin(9600);
	Serial.println("Emilie's House V 1.0");


	//wait a second for power stability before calibration
	delay(1000);

	for(auto& sensor : _sensors){
		sensor.begin(4);
		sensor.setSampleInterval(0);
		sensor.setEmaAlpha(0.95f);
		sensor.calibrate();
	}

	// for(int pin : _PIN_LEDS){
	// 	pinMode(pin, OUTPUT);
	// 	digitalWrite(pin, 0);
	// }

	pinMode(_PIN_ACTION, OUTPUT);
	digitalWrite(_PIN_ACTION, 0);

	_setupFsm();


	// _onEnteringAction();
	// _onRunFinished();
	// delay(300);
	// _onLeavingAction();
}



void loop()
{
	_fsm.execute();
	delay(1); // delay in between reads for stability

	// _onRunFinished();
}
