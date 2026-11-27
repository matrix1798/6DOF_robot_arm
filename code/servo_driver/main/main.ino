#include <SCServo.h>
#include <vector>

SMS_STS Servo_ST;
// the uart used to control servos.
// GPIO 18 - S_RXD, GPIO 19 - S_TXD, as default.
#define S_RXD 18
#define S_TXD 19
#define NUM_SERVOS 6


std::vector<int> servo_list;
static unsigned long lastSendTime = 0;

byte id_array[NUM_SERVOS] = {1,2,3,4,5,6};
int16_t pos_array[NUM_SERVOS] = {0,0,0,0,0,0};
uint16_t spd_array[NUM_SERVOS];
byte acc_array[NUM_SERVOS];

int speed_servo;

//feedback data
int pos;
int voltage;
int temper;
int current;
int move;
int load;
int speed;
int16_t pos_feed_array[NUM_SERVOS];
int16_t voltage_feed_array[NUM_SERVOS];
int16_t temper_feed_array[NUM_SERVOS];
int16_t current_feed_array[NUM_SERVOS];
int16_t move_feed_array[NUM_SERVOS];
int16_t load_feed_array[NUM_SERVOS];
int16_t speed_feed_array[NUM_SERVOS];

// variable to recv data
const byte num_chars = 128;
char received_chars[num_chars];
boolean new_data = false;

void setup() {
  //connect config
  Serial.begin(115200);
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  Servo_ST.pSerial = &Serial1;
  delay(5000);

  //Scan avaiable servo ID
  Serial.println("\nZaczynamy skanowanie:");
  for(int i = 0; i <= 100; i++){
    int ID = Servo_ST.Ping(i);
    if(ID != -1){
      Serial.printf("Znaleziono serwo o ID: %d\n", ID);
      servo_list.push_back(ID);
      delay(200);
    }
  }

  delay(1000);

  Serial.println("Dostepne ID serw: ");
  for (int num: servo_list){
    Serial.println(num);
  }

  // disable hardware speed and accleration limits
  for(int i = 0; i < NUM_SERVOS; i++){
    spd_array[i] = 0;
    acc_array[i] = 0;
  }

}

void loop() {

  // read all data from servos
  for (int i = 0; i < 6 ; i++){
    int id = id_array[i];
    if(Servo_ST.FeedBack(id)!=-1){
      pos_feed_array[i] = Servo_ST.ReadPos(id);
      voltage_feed_array[i] = Servo_ST.ReadVoltage(id);
      temper_feed_array[i] = Servo_ST.ReadTemper(id);
      current_feed_array[i] = Servo_ST.ReadCurrent(id);
      move_feed_array[i] = Servo_ST.ReadMove(id);
      load_feed_array[i] = Servo_ST.ReadLoad(id);
      speed_feed_array[i] = Servo_ST.ReadSpeed(id);
    }
  }

  if ((millis() - lastSendTime) > 100){
    sendMessage();
    lastSendTime = millis();
  }
  recvMessage();
  //Serial.println("Czekam na dane: ");
  if(new_data == true){
    convertData();

    Serial.print("Odczytane pozycje: ");
    Serial.printf("%d, %d\n",pos_array[0],pos_array[1]);
    Servo_ST.SyncWritePosEx(id_array, NUM_SERVOS,pos_array, spd_array, acc_array);
    
    new_data = false;
  }

}

// reading signs from USB port without cpu blocking (no delay)
void recvMessage() {
  static boolean recv_in_progress = false;
  static byte ndx = 0;
  char start_marker = '<';
  char end_marker = '>';
  char rc;

  while(Serial.available() > 0 && new_data == false) {
    rc = Serial.read();

    if(recv_in_progress == true) {
      if (rc != end_marker) {
        received_chars[ndx] = rc;
        ndx++;
        if(ndx >= num_chars) { ndx = num_chars -1; }
      }
      else {
        received_chars[ndx] = '\0'; // Zakończenie stringa
        recv_in_progress = false;
        ndx = 0;
        new_data = true;
      }
    }
    else if(rc == start_marker) {
      recv_in_progress = true;
    }
  }
}

// send feedback data from all servos
void sendMessage() {

  char mesg_part[100] = "";
  char message[600] = "<";
  for (int i = 0; i < NUM_SERVOS; i++){
    int id = id_array[i];
    sprintf(mesg_part, "%d, %d, %d, %d, %d, %d, %d, %d; ", id, pos_feed_array[i], temper_feed_array[i], voltage_feed_array[i], current_feed_array[i], move_feed_array[i], load_feed_array[i], speed_feed_array[i]);
    strcat(message, mesg_part);
  }

  strcat(message,">");

  Serial.println(message);

}

// Split received_chars
void convertData() {
  char * speeds_part = strtok(received_chars, "|");
  char * positions_part = strtok(NULL, "|");

  if (speeds_part != NULL) {
    char * s_token = strtok(speeds_part, ",");
    int last_speed = 0;
    for (int i = 0; i < NUM_SERVOS; i++) {
      if (s_token != NULL) {
        last_speed = atoi(s_token);
        spd_array[i] = last_speed;
        s_token = strtok(NULL, ",");
      } else {
        spd_array[i] = last_speed;
      }
    }
  }

  if (positions_part != NULL) {
    char * p_token = strtok(positions_part, ",");
    for (int i = 0; i < NUM_SERVOS; i++) {
      if (p_token != NULL) {
        pos_array[i] = atoi(p_token);
        p_token = strtok(NULL, ",");
      }
    }
  }

}