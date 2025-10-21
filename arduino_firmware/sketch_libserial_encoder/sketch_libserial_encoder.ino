

 /*! A macro that defines pin wheel left tach. */
#define PIN_WHEEL_LEFT_TACH         int(0)

/*! A macro that defines pin wheel right tach. */
#define PIN_WHEEL_RIGHT_TACH        int(1)

/*! A macro that defines pin int wheel right tach. */
/*! A macro that defines pin wheel right dir. */
#define PIN_WHEEL_DIR         int(4)   // The PIN value changes 1 when wheel move forward, 0 when wheel move backwards



const unsigned long sample_rate_hz  = 40; 
const unsigned long baudrate = 9600;
const unsigned long delay_ms = 20; 
unsigned long current_time_ms = 0;


unsigned long left_wheel_tach = 0;
unsigned long right_wheel_tach = 0;
int wheel_direction = 0;

void interrupt_wheel_left();
void interrupt_wheel_right();
char req;


void setup() 
{
  // put your setup code here, to run once:
    attachInterrupt(digitalPinToInterrupt(0), &interrupt_wheel_left, RISING);
    attachInterrupt(digitalPinToInterrupt(1), &interrupt_wheel_right, RISING);

    pinMode(PIN_WHEEL_DIR, INPUT);
    wheel_direction = digitalRead(PIN_WHEEL_DIR);
    Serial.begin(baudrate);
    delay(delay_ms);
}

void loop() 
{
  // put your main code here, to run repeatedly:

if(millis() - current_time_ms >= (40000/sample_rate_hz)) 
{  // updates every second
    float seconds_passed = (millis() - current_time_ms) / 1000;
    current_time_ms = millis();
    send_data();
}

}


void send_data() {
    int vals = Serial.readBytesUntil('\r',&req, 2);
    Serial.print("value read ");
    Serial.println(req);


    if (req == 'r')
    {
        left_wheel_tach = 0;
        right_wheel_tach = 0;
        wheel_direction = digitalRead(PIN_WHEEL_DIR);
    } 
    else    
    {
       
        Serial.print(left_wheel_tach);
        Serial.print(" ");
        Serial.print(right_wheel_tach);
        Serial.print(" ");
        Serial.print(wheel_direction);
        Serial.println();
    }
    req = "";
}


void interrupt_wheel_left() 
{
    left_wheel_tach++;
}


void interrupt_wheel_right() 
{
    wheel_direction = digitalRead(PIN_WHEEL_DIR);
    right_wheel_tach++; // count nr of ticks, overflow 
}
