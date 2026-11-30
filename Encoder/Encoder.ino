// Encoder Pins on Arduino Uno
const int encoderA = 2; // INT0
const int encoderB = 3; // INT1

volatile long encoder_count = 0;
unsigned long last_print_time = 0;

// Function Declarations
void encoderISR_A();
void encoderISR_B();

void setup()
{
  Serial.begin(9600);

  // Enable internal pullup resistors
  pinMode(encoderA, INPUT_PULLUP);
  pinMode(encoderB, INPUT_PULLUP);

  // Attach separate interrupt routines to each pin
  attachInterrupt(digitalPinToInterrupt(encoderA), encoderISR_A, CHANGE);
  attachInterrupt(digitalPinToInterrupt(encoderB), encoderISR_B, CHANGE);

  Serial.println("--- Encoder Ticks Test Started ---");
}

// ISR triggered whenever Pin A changes state
void encoderISR_A()
{
  bool a = digitalRead(encoderA);
  bool b = digitalRead(encoderB);
  encoder_count += (a == b) ? 1 : -1;
}

// ISR triggered whenever Pin B changes state
void encoderISR_B()
{
  bool a = digitalRead(encoderA);
  bool b = digitalRead(encoderB);
  encoder_count += (a != b) ? 1 : -1;
}

void loop()
{
  // Print count every 100 ms
  if (millis() - last_print_time >= 100)
  {
    last_print_time = millis();

    // Safely copy encoder_count in a critical section
    noInterrupts();
    long current_ticks = encoder_count;
    interrupts();

    // Format output with explicit '+' or '-' sign
    Serial.print("Ticks: ");
    if (current_ticks > 0)
    {
      Serial.print("+");
    }
    Serial.println(current_ticks);
  }
}
