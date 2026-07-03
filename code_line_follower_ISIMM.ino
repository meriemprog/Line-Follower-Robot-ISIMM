// -------------------------------------------- Moteurs ---------------------------------------
#define RightMotor1 10 // forward (IN1) ymin
#define RightMotor2 11 // backward (IN2)
#define LeftMotor1 3   // forward (IN3) ysar
#define LeftMotor2 5   // backward (IN4)

float motorCoeff = 1.09; // compensation si un moteur est plus rapide que l'autre
int speed = 150;

// ------------------------------------- Capteurs ------------------------------------
int Sensor[] = {A5, A4, A3, A2, A1, A0}; // A0 = gauche, A5 = droite
char sensorValChar[7] = "\0";            // string pour état des capteurs
int sensorVal[6];                         // valeur binaire des capteurs
int threshold[6];                         // seuil de détection noir/blanc
int penderations[6] = {-3, -2, -1, 1, 2, 3};
int penderationsRight[6] = {-3, -2, -1, 3,6, 9};
int penderationsRightmin[6] = {0, -2, -1, 1, 2, 3};
int penderationsLeft[6] = {-15, -10, -5, 1, 2, 3};

int tabChoice = 0; // 0 = penderations, 1 = penderationsRight, 2=penderationsRightmin

// ------------------------------------ PID -----------------------------------------
float Kp = 20;
float Kd = 0;

float error = 0;
float previousError = 0;

// ----------------------------------------- Autres pins -----------------------------------------
#define LED_PIN  13
#define BUTTON_PIN 2

unsigned long time;

// ----------------------------------------------- Setup -----------------------------------------------------
void setup() {
  // Définir les entrées/sorties
  pinMode(LeftMotor1, OUTPUT);
  pinMode(LeftMotor2, OUTPUT);
  pinMode(RightMotor1, OUTPUT);
  pinMode(RightMotor2, OUTPUT);

  pinMode(BUTTON_PIN, INPUT);
  pinMode(LED_PIN, OUTPUT);

  for (int i = 0; i < 6; i++)
    pinMode(Sensor[i], INPUT_PULLUP);

  Serial.begin(9600);
  calibrage(); // calibrage sur fond blanc puis noir

  while (digitalRead(BUTTON_PIN) == HIGH) {} // attente bouton pressé*/
  delay(300);

  runMotors(70, 70); // petit démarrage
  delay(500);
}


// --------------------------------------------- Fonctions --------------------------------------

//------------------------------------------- Calibration des capteurs--------------------------------
void calibrage() {

  long moyWhite[6] = {0, 0, 0, 0, 0, 0};
  long moyBlack[6] = {0, 0, 0, 0, 0, 0};

  int n = 100;


  digitalWrite(LED_PIN, HIGH);

  Serial.println("Debut lecture blanc");
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < 6; j++)
      moyWhite[j] += analogRead(Sensor[j]);
    delay(20);
  }
  Serial.println("Fin lecture blanc");

  digitalWrite(LED_PIN, LOW);
  delay(3000);
  digitalWrite(LED_PIN, HIGH);

  Serial.println("Debut lecture noir");
  for (int i = 0; i < n; i++) {
    for (int j = 0; j < 6; j++)
      moyBlack[j] += analogRead(Sensor[j]);
    delay(20);
  }
  digitalWrite(LED_PIN, LOW);
  Serial.println("Fin lecture noir");

  for (int i = 0; i < 6; i++) {
    threshold[i] = (moyBlack[i] + moyWhite[i]) / (n * 2);
    Serial.println(threshold[i]);
  }
}

// -------------------------------runMotors------------------------------------------------
void runMotors(int left, int right) {
  left = checkMotorVal(left );
  right = checkMotorVal(right* motorCoeff);

  if (left >= 0) {
    analogWrite(LeftMotor1, left);
    analogWrite(LeftMotor2, 0);
  } else {
    analogWrite(LeftMotor1, 0);
    analogWrite(LeftMotor2, abs(left));
  }

  if (right >= 0) {
    analogWrite(RightMotor1, right);
    analogWrite(RightMotor2, 0);
  } else {
    analogWrite(RightMotor1, 0);
    analogWrite(RightMotor2, abs(right));
  }
}

// ----------------------------------------------------Limite PWM [-255,255]-------------------------------------------
int checkMotorVal(int a) {
  if (a > 255) return 255;
  if (a < -255) return -255;
  return a;
}

// -----------------------------------Lecture moyenne des capteurs et conversion en 0/1------------------------
void readSensors() {
  int n = 4;

  for (int i = 0; i < 6; i++) sensorVal[i] = 0;

  for (int i = 0; i < n; i++) {
    for (int j = 0; j < 6; j++)
      sensorVal[j] += analogToDigital(analogRead(Sensor[j]), threshold[j]);
  }

  for (int i = 0; i < 6; i++) {
    sensorVal[i] = (sensorVal[i] > 0) ? 1 : 0;
    sensorValChar[i] = (sensorVal[i] == 1) ? '1' : '0';
  }
  sensorValChar[6] = '\0';
}

// ------------------------------Convertit lecture analogique en digital-------------------------------------------------
int analogToDigital(int reading, int th) {
  return (reading < th) ? -1 : 1; // blanc=-1, noir=1
}

// ------------------------------------------Calcul de l'erreur pour le PID----------------------------------------
void calculErreur() {
  error = 0;
  if (tabChoice == 0) {
    for (int i = 0; i < 6; i++)
      if (sensorVal[i] == 1) error += penderations[i];
  } else if(tabChoice == 1){
    for (int i = 0; i < 6; i++)
      if (sensorVal[i] == 1) error += penderationsRight[i];
  }
  else if(tabChoice == 2){
    for (int i = 0; i < 6; i++)
      if (sensorVal[i] == 1) error += penderationsRightmin[i];
  }
  else if(tabChoice == 3){
    for (int i = 0; i < 6; i++)
      if (sensorVal[i] == 1) error += penderationsLeft[i];
  }
}

// ------------------------------------------------------Calcul PID-----------------------------------
int calculPID() {
  calculErreur();

  if (strcmp(sensorValChar, "000000") == 0)
    error = previousError;

  float output = Kp * error + Kd * (error - previousError);
  previousError = error;

  return (int)output;
}

// -------------------Exécute les moteurs selon correction PID----------------------------------------
void RunPID(int speedMoy) {
  int consigne = calculPID();
  runMotors(speedMoy + consigne, speedMoy - consigne);
}
//------------------------------------------------------readSensorsInverse------------------------------------------------------------

void readSensorsInverse() 
{
  int n = 4;

  for (int i = 0; i < 6; i++) sensorVal[i] = 0;

  for (int i = 0; i < n; i++) 
  {
    for (int j = 0; j < 6; j++)
      sensorVal[j] += analogToDigital(analogRead(Sensor[j]), threshold[j]);
  }

  for (int i = 0; i < 6; i++)
  {
    sensorVal[i] = (sensorVal[i] < 0) ? 1 : 0; // Inversion : positif=0, négatif=1
    sensorValChar[i] = (sensorVal[i] == 1) ? '1' : '0';
  }
  sensorValChar[6] = '\0';
}


//--------------------------------stopMotors---------------------------------------------

void stopMotors() 
{
  analogWrite(LeftMotor1, 0);
  analogWrite(LeftMotor2, 0);
  analogWrite(RightMotor1, 0);
  analogWrite(RightMotor2, 0);
}

void stopLeftMotor() 
{
  analogWrite(LeftMotor1, 0);
  analogWrite(LeftMotor2, 150);
  analogWrite(RightMotor1, 150);
  analogWrite(RightMotor2, 0);
}

void stopRightMotor() 
{
  analogWrite(LeftMotor1, 150);
  analogWrite(LeftMotor2, 0);
  analogWrite(RightMotor1, 0);
  analogWrite(RightMotor2, 100);
}


int flag=1;

// ----------------- detecteflag -----------------
void detectFlag()
{
  switch(flag)
  {
    case 1 : 
    {
      if((!strcmp(sensorValChar,"111111"))&&((millis()-time)>200))
      {
        time=millis();  
        flag++;
        stopMotors();
        digitalWrite(LED_PIN, HIGH); 
        delay(500);                  
        digitalWrite(LED_PIN, LOW);
      }
    } break;
    case 2 : 
    {
      if(!strcmp(sensorValChar,"111111")&&((millis()-time)>1500))
      {  
        flag++;
        //Kp=23;
        stopMotors();
        digitalWrite(LED_PIN, HIGH); 
        delay(200);                  
        digitalWrite(LED_PIN, LOW);
        stopRightMotor();
        delay(120);
        RunPID(80);
        delay(200);
        tabChoice=1;
        time=millis(); 

      }
      
    } break;

    case 3: //yokhrenj m samsa
    {
      if((millis()-time)>3500)
      { 
       // stopMotors();
        //delay(5000);
        flag++;
        tabChoice=0;
        digitalWrite(LED_PIN, HIGH); 
         delay(200);            
        digitalWrite(LED_PIN, LOW);
        time=millis();
      }
    } break;

    case 4 : //ki yalka awel doura ysar
    {
      if(((millis()-time)>2800)&&(nb_black()))
      {
       
        flag++;
        digitalWrite(LED_PIN, HIGH); 
        stopMotors();
        delay(200);
        runMotors(100,80);
        delay(150);                        
        digitalWrite(LED_PIN, LOW);
        time=millis();
     }
      
    } break;

    
    case 5 : //ki yalka theni doura ysar
    {
      if(((millis()-time)>200)&&(nb_black()))
      {
        flag++;
        digitalWrite(LED_PIN, HIGH); 
        stopMotors();
        delay(200);
        runMotors(100,80);
        delay(150);                  
        digitalWrite(LED_PIN, LOW);
        time=millis();
     }
      
    } break;

    case 6://ki yalka theleth doura ysar
    {
      if((nb_black())&&((millis()-time)>150))
      {
        flag++;
        digitalWrite(LED_PIN, HIGH);                 
        stopLeftMotor();
        delay(100);
        digitalWrite(LED_PIN, LOW);
        time=millis(); 


      }
    }break;
    
    case 7: //yodkhel lel bidha
    {
      if((!strcmp(sensorValChar,"100111")) || (!strcmp(sensorValChar,"110011")) || (!strcmp(sensorValChar,"111001")) || (troisnoirs()))  {
        flag ++;
        stopMotors();
        digitalWrite(LED_PIN, HIGH);                 
        delay(200);
        digitalWrite(LED_PIN, LOW);
        stopMotors();
        delay(5000);
        time=millis();
      }
       
    }break;
    
    case 8: 
    {
      if((nb_black2()) && ((millis()-time)>800)){
        flag++;
        stopLeftMotor();
        delay(150);
        runMotors(80,80);
        delay(400);
        stopMotors();
        delay(5000);
      }
    } break;
    /*case 7:
    {
      if(!strcmp(sensorValChar,"111111") && ((millis()-time)>4000)){
        flag++;
        runMotors(120,120);
        delay(100);
      }

    }break;*/
     
  }
}
int nb_black1(){
  int s=0;
  for(int i=0; i<6 ; i++){
   if (sensorVal[i]==1){
      s++; 
  } 
  }
  return s>=3;
} 

int nb_black(){
  int s=0;
  for(int i=0; i<6 ; i++){
   if (sensorVal[i]==1){
      s++; 
  } 
  }
  return s>=4;
} 


int nb_black2(){
  int s=0;
  for(int i=0; i<6 ; i++){
   if (sensorVal[i]==1){
      s++; 
  } 
  }
  return s>=5;
} 

int troisnoirs(){
  int s=0;
  for(int i=1; i<5 ; i++){
   if (sensorVal[i]==1){
      s++; 
  } 
  }
  return s==3;
} 

// ---------------------------- Loop ----------------------------------
void loop() 
{
  readSensors(); 
  detectFlag();


  switch(flag)
  {
    case 1 : 
    {
      RunPID(80);
    
    }break;

    case 2 :
    {
      RunPID(80);

    }break;
    case 3 : 
    {
       RunPID(60);
    }break;

    case 4 : 
    {

      RunPID(80);
    }break;
    case 5: 
    {
    
      RunPID(80);

    }break;
    case 6: 
    {
    
      RunPID(80);

    }break;
    case 7:
    {
      RunPID(80);
    }break;

    case 8:
    {
      readSensorsInverse();
      RunPID(80);
    }break;

    case 9:{

    }break;
  }
}

