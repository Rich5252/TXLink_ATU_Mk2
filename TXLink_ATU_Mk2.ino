#include <EEPROM.h>

//note: all relay pin output states: 0 = relay released, 1 = relay pulled in
// C relays pull in to enable a capacitor
//A6 and A7 not output pins
#define C0pin A4    //nom 10pF
#define C1pin A3    //nom 18pF
#define C2pin A2    //nom 41pF
#define C3pin A5    //nom 74pF
#define C4pin A1    //nom 163pF
#define C5pin 11    //nom 329pF
#define C6pin A0    //nom 675pF

#define CIOpin 12   //switches C between Source and Load side
//pin output state, 0 = relay released, 1 = relay pulled in
#define S 1     //C on Source (TX) side
#define L 0     //C on Load (ANT) side

const char* const strSL[] = {"L", "S"};

//all L relays pull in to enable an inductor
// Lminpin shorts L3, L5, L6 to reduce stray inductance when low L values are selected
#define L0pin 9     //nom 20nH
#define L1pin 8     //nom 40nH
#define L2pin 7     //nom 80nH
#define L3pin 5     //nom 160nH
#define L4pin 6     //nom 320nH
#define L5pin 4     //nom 640nH
#define L6pin 3     //nom 2751 for 7MHz match
#define Lminpin  2   //shorts L3pin, L5pin, L6pin to reduce strays on low L values

//When enabled the resistor is switched out for latching
#define PWM_PWRpin 10

#define relayDelay 3     //ms wait after each relay pull-in, spreads the inrush on the 14.3 V rail



const int Cpins[] = { C6pin, C5pin, C4pin, C3pin, C2pin, C1pin, C0pin };
const long Cvalues[] = { 675, 329, 163, 74, 41, 18, 10 };   //pF values measured minus residual (5MHz)
const long Cresidual = 34;                                  //pF value measured at C = 0
//nominal binary banks - replace with measured steps (pF, nH) once the caps and coils are in
//each step must be larger than the sum of all the smaller ones, or {+c} {-c} {+l} {-l} will skip
    

const int Lpins[] = {L6pin, L5pin, L4pin, L3pin, L2pin, L1pin, L0pin};
const long Lvalues[] = {2971, 638, 322, 159, 84, 42, 18};   //nH values measured minus residual (5MHz)
                                                            //L6 at 7.2MHz ~ 3150 - 79 = 3071 nH
const long Lresidual = 79;                                  //nH measured at L = 0

long ReqC = 0;    //requested
long ReqL = 0;
int  ReqSL = S;
int bCurC = 0;    //current binary
int bCurL = 0;
long CurC = 0;    //current actual
long CurL = 0;
int lastTune = -1;      //force it reset first time it gets F command
long nCurFreq = 18100000;
int CurTuneBank = 0;

//used to cycle through increments
long incrC = 0;
long incrL = 0;
bool incrCL = true;
long rng = 2;

//Preset bands for {Fx} command
//base tables are held in flash (PROGMEM), use loadBaseTunes() to copy them into last.Tune
struct defTune {long Fmin; long Fmax; long Lval; long Cval; int SLval;};

const defTune TuneBase0[] PROGMEM = {7000000, 7200000, 1765, 769, L,
                      10100000, 10150000, 665, 492, S,
                      14000000, 14350000, 100, 470, S,
                      18068000, 18168000, 475, 0, S,
                      21000000, 21050000, 190, 220, S,
                      21050000, 21450000, 190, 220, S,
                      24890000, 24990000, 415, 22, S,
                      28000000, 28100000, 385, 0, S,
                      28100001, 29700000, 415, 57, S,
                      50250000, 51000000, 0, 10, S,
                      50000000, 50250000, 33, 20, S,
                      0, 1000000000, 0, 0, L,             //spare
                      0, 1000000000, 0, 0, L,             //spare
                      0, 1000000000, 0, 0, L,             //spare
                      0, 1000000000, 0, 0, L,             //spare
                      0, 1000000000, 0, 0, L             //spare
                      };

const defTune TuneBase1[] PROGMEM = {7000000, 7200000, 1765, 769, L,
                        10100000, 10150000, 665, 492, S,
                        14000000, 14350000, 100, 470, S,
                        18068000, 18168000, 475, 0, S,
                        21000000, 21050000, 190, 220, S,
                        21050000, 21450000, 190, 220, S,
                        24890000, 24990000, 415, 22, S,
                        28000000, 28100000, 385, 0, S,
                        28100001, 29700000, 415, 57, S,
                        50250000, 51000000, 90, 0, S,
                        50000000, 50250000, 33, 20, S,
                        0, 1000000000, 0, 0, L,
                        0, 1000000000, 0, 0, L,
                        0, 1000000000, 0, 0, L,
                        0, 1000000000, 0, 0, L,
                        0, 1000000000, 0, 0, L             //spare
                      };                         
const int ndefTune = sizeof(TuneBase0) / sizeof(defTune);
const int nBanks = 2;
                           
struct eepromStore {char check[3]; long Lval; long Cval; int SLval; long CurF; int CurTuneBank; defTune Tune[nBanks][ndefTune];};
eepromStore last;

char strCommand[16] = "";     //build commands one char at a time, chars that do not fit are dropped
byte cmdLen = 0;


void setup() {
  // put your setup code here, to run once:

  Serial.begin(115200);
  //while (!Serial) ;
  Serial.println(F("{~ATU2}"));
  //Serial.setTimeout(100);
  
  pinMode(C0pin, OUTPUT);
  pinMode(C1pin, OUTPUT);
  pinMode(C2pin, OUTPUT);
  pinMode(C3pin, OUTPUT);
  pinMode(C4pin, OUTPUT);
  pinMode(C5pin, OUTPUT);
  pinMode(C6pin, OUTPUT);
  pinMode(CIOpin, OUTPUT);
  
  pinMode(L0pin, OUTPUT);
  pinMode(L1pin, OUTPUT);
  pinMode(L2pin, OUTPUT);
  pinMode(L3pin, OUTPUT);
  pinMode(L4pin, OUTPUT);
  pinMode(L5pin, OUTPUT);
  pinMode(L6pin, OUTPUT);
  pinMode(Lminpin, OUTPUT);

  pinMode(PWM_PWRpin, OUTPUT);

  ReqL = 0;
  ReqC = 0;
  ReqSL = L;
      
  loadFromEEPROM(0, last);
  if (strcmp(last.check, "OK") == 0)
  {                             //valid storage
    ReqL = last.Lval;
    ReqC = last.Cval;
    ReqSL = last.SLval;
    nCurFreq = last.CurF;
    CurTuneBank = last.CurTuneBank;       
  }
  else
  {                       //first time stored
    SetL(ReqL, 0);  
    SetC(ReqC, 0, ReqSL);
    strcpy(last.check, "OK");
    last.Cval = ReqC;
    last.Lval = ReqL;
    last.SLval = ReqSL;
    last.CurF = nCurFreq;
    last.CurTuneBank  = CurTuneBank;
    loadBaseTunes();
    saveToEEPROM(0, last);
  }
  SetAll();

 //   digitalWrite(PWM_PWRpin, 1);
  //analogWrite(PWM_PWRpin, 255);               
}

void loop() 
{

  ProcessSerialIn();        //inputs from SDR UNO user interface
                            //sent via TXLink CPU
  //delay(10);
}


void ProcessSerialIn()
{
  //receives all messages sent by TXLink. Use only LOWER case commands for ATU etc
  //uses the "{f18100000}" freq set command to set the correct band
  //this command is echoed by TXLink when it gets freq from SDRuno Plugin
  
  char nextChar = 0;

  while (Serial.available())
  {
    nextChar = Serial.read();

    Serial.print(nextChar);
    if (nextChar == '{')
    {
      clearCommand();
    }
    else if (nextChar == '}')
    {  
      if (strcmp(strCommand, "f") == 0)
      {
        //"f" with no number - use current freq
        FindTune(nCurFreq, CurTuneBank, true);
        clearCommand();        
      }
      else if (strCommand[0] == 'f')     //TX frequency
      {
        //new frequency complete
        long nFreq = atol(strCommand + 1);
        FindTune(nFreq, CurTuneBank, false);
        clearCommand();
      }
      else if (strCommand[0] == 'b')
      {
        //swap current tune bank
        CurTuneBank == 0 ? CurTuneBank = 1: CurTuneBank = 0;
        FindTune(nCurFreq, CurTuneBank, true);    //reset from new last.Tune bank
        clearCommand();
      }               
      else if (strCommand[0] == 'r')
      {
        //reset to the base tune set
        loadBaseTunes();
        FindTune(nCurFreq, CurTuneBank, true);   //reset current settings
      }
      else if (strCommand[0] == 'i')
      {
        ReqSL = S;
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand[0] == 'o')
      {
        ReqSL = L;
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand[0] == 'c')
      {
        ReqC = atol(strCommand + 1);
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand[0] == 'l')
      {
        ReqL = atol(strCommand + 1);
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strncmp(strCommand, "+c", 2) == 0)
      {
        ReqC = bToC(++bCurC);
        Serial.println(ReqC);
        SetAll();
      }
      else if (strncmp(strCommand, "-c", 2) == 0)
      {
        ReqC = bToC(--bCurC);
        SetAll();
      }
      else if (strncmp(strCommand, "+l", 2) == 0)
      {
        ReqL = bToL(++bCurL);
        SetAll();
      }
      else if (strncmp(strCommand, "-l", 2) == 0)
      {
        ReqL = bToL(--bCurL);
        SetAll();
      }
      else if (strCommand[0] == '?')
      {
        SetAll();
      }
      else if (strCommand[0] == 's')
      {
        //update last.Tune data to current settings and save
        //find freq index
        for (int i = 0; i < ndefTune; i++)
        {
          if (nCurFreq >= last.Tune[CurTuneBank][i].Fmin && nCurFreq <= last.Tune[CurTuneBank][i].Fmax)
          {
              //found it
              //store the actual values set by the relays, not the values requested
              last.Tune[CurTuneBank][i].Lval = CurL;
              last.Tune[CurTuneBank][i].Cval = CurC;
              last.Tune[CurTuneBank][i].SLval = ReqSL;

              if (last.Tune[CurTuneBank][i].Fmin == 0)   //special case of pass through
              {
                last.Tune[CurTuneBank][i].Lval = 0;
                last.Tune[CurTuneBank][i].Cval = 0;
                last.Tune[CurTuneBank][i].SLval = L;
              }

              //update eprom where required
              saveToEEPROM(0, last);
              Serial.print(F("F =")); Serial.print(nCurFreq);
              if (last.Tune[CurTuneBank][i].Fmin == 0) {Serial.println(F(" NOT saved - outside the tune bands, pass through only"));}
              else {Serial.println(F(" current saved in eeprom"));}
              break;
          }
        }
      }
      else if (strCommand[0] == 'p')
      {
        //print out stored settings
        Serial.println(); Serial.print(F("TuneBank = ")); Serial.println(CurTuneBank);
        for (int i = 0; i < ndefTune; i++)
        {
         
         Serial.print(last.Tune[CurTuneBank][i].Fmin);
         Serial.print(F(", ")); Serial.print(last.Tune[CurTuneBank][i].Fmax);
         Serial.print(F(", ")); Serial.print(last.Tune[CurTuneBank][i].Lval);
         Serial.print(F(", ")); Serial.print(last.Tune[CurTuneBank][i].Cval);
         Serial.print(F(", ")); Serial.print(strSL[last.Tune[CurTuneBank][i].SLval]);
         if (i < ndefTune - 1) {Serial.print(F(","));}
         Serial.println();
        }
        //current relay settings, may not have been saved
        Serial.print(F("Live now: f = ")); Serial.print(nCurFreq);
        Serial.print(F(", L = ")); Serial.print(CurL);
        Serial.print(F(", C = ")); Serial.print(CurC);
        Serial.print(F(", ")); Serial.println(strSL[ReqSL]);
      }
      clearCommand();
    }
    else
    {
      //add next char to string
      if (cmdLen < sizeof(strCommand) - 1)
      {
        strCommand[cmdLen++] = nextChar;
        strCommand[cmdLen] = 0;
      }
    }
  }
}

void clearCommand()
{
  cmdLen = 0;
  strCommand[0] = 0;
}

void loadBaseTunes()
{
  //copy the base tune tables from flash into the working set
  memcpy_P(last.Tune[0], TuneBase0, sizeof(TuneBase0));
  memcpy_P(last.Tune[1], TuneBase1, sizeof(TuneBase1));
}

void setRelay(int pin, int on)
{
  //wait only when a relay is actually being turned on
  bool pullIn = on && !digitalRead(pin);
  digitalWrite(pin, on);
  if (pullIn) {delay(relayDelay);}
}

bool FindTune(long Freq, int TuneBank, bool setAlways)
{
  for (int i = 0; i < ndefTune; i++)
  {
    if (Freq >= last.Tune[TuneBank][i].Fmin && Freq <= last.Tune[TuneBank][i].Fmax)
    {
      //band found
      nCurFreq = Freq;      // 2027-01-01: always track the TX frequency, so "f =" in every reply is the current one
                            // (it used to change only when the band slot changed, and showed a stale frequency)
      if ( i != lastTune || setAlways)
      {
        ReqL = last.Tune[TuneBank][i].Lval;
        ReqC = last.Tune[TuneBank][i].Cval;
        ReqSL = last.Tune[TuneBank][i].SLval;
        incrL = 0;
        incrC = 0;
        incrCL = true;
        nCurFreq = Freq;
        CurTuneBank = TuneBank;
        Serial.println(); Serial.println(Freq);
        SetAll();     //prints CL values
        lastTune = i;
      }
      return true;  
    }
  }
  Serial.print(Freq); Serial.println(F(" not found"));
  return false;
}

void SetAll()
{
      Serial.print(F("f = ")); Serial.println(nCurFreq);
      Serial.print(F("b = ")); Serial.println(CurTuneBank);

      digitalWrite(PWM_PWRpin, HIGH);   // short the resistor: full voltage
      delay(2);
      SetL(ReqL, incrL);
      SetC(ReqC, incrC, ReqSL);
      delay(30);                        // let the relays pull in
      digitalWrite(PWM_PWRpin, LOW);    // resistor back in: hold
    
      //update EEPROM if needed
      last.Cval = ReqC;
      last.Lval = ReqL;
      last.SLval = ReqSL;
      last.CurF = nCurFreq;
      last.CurTuneBank = CurTuneBank;
      saveToEEPROM(0, last);
}


void SetC(long pF, long incr, int SL)
{
    int i = 0;
    int actual = 0;
    int b = 0;

    //compute requested value
    for (i = 0; i < 7; i++)
    {
      if (pF >= Cvalues[i] || ((i == 6) && (pF >= Cvalues[i] / 2)))   //closest to lowest
      {
        bitWrite(b , 6 - i, 1);
        pF = pF - Cvalues[i];
        if (pF <=0) {break;}
      }
    }

    b = b + incr;

    //set pins
    for (i = 0; i < 7; i++)
    {
      setRelay(Cpins[i], bitRead(b, 6 - i));
      actual = actual + Cvalues[i] * bitRead(b, 6 - i);
    }
    setRelay(CIOpin, SL);
    
    bCurC = b;
    CurC = actual;
    Serial.print(F("C = ")); Serial.print(b, BIN); Serial.print(F(" ")); Serial.print(actual); Serial.print(F(" ")); Serial.println(strSL[SL]);
}


void SetL(long nH, long incr)
{
    //sequence here avoids changing pins if already set
    int i = 0;
    int actual = 0;
    int b = 0;

    //compute requested value
    for (i = 0; i < 7; i++)
    {
      if (nH >= Lvalues[i] || ((i == 6) && (nH >= Lvalues[i] / 2)))   //closest to lowest)
      {
        bitWrite(b , 6 - i, 1);
        nH = nH - Lvalues[i];
        if (nH <= 0) {break;}
      }
    }

    b = b + incr;

    //Lmin relay shorts out L3, L5, L6 when none of them is in use
    //NC contact, like all the L relays: 0 = shorted, 1 = contact open, L in circuit
    bool lowL = (b & 0b1101000) == 0;
    if (lowL) {setRelay(Lminpin, 0);}      //apply the short before the high L relays drop out

    //set pins
    for (i = 0; i < 7; i++)
    {
      setRelay(Lpins[i], bitRead(b, 6 - i));
      actual = actual + Lvalues[i] * bitRead(b, 6 - i);
    } 
    if (!lowL) {setRelay(Lminpin, 1);}     //open the short once the L relays are set

    bCurL = b;
    CurL = actual;
    Serial.print(F("L = ")); Serial.print(b, BIN); Serial.print(F(" ")); Serial.println(actual);
}

int bToC(int bC)
{
    //convert binary C digits to C value  
    int Cval = 0;
    int i = 0;

    if (bC >=127) {bC = 127;}
    if (bC <=0) {bC = 0;}

    for (i = 0; i < 7; i++)
    {
      Cval = Cval + Cvalues[i] * bitRead(bC, 6 - i);
    }

    return Cval;
}

int bToL(int bL)
{
  //convert binary L digits to L value
    int Lval = 0;
    int i = 0;

    if (bL >=127) {bL = 127;}
    if (bL <=0) {bL = 0;}

    for (i = 0; i < 7; i++)
    {
      Lval = Lval + Lvalues[i] * bitRead(bL, 6 - i);
    }

    return Lval;
}

// Function to save a custom struct to EEPROM
void saveToEEPROM(int startAddress, const eepromStore &data) {
  const byte *ptr = (const byte*)(const void*)&data; // Byte pointer to data
  for (unsigned int i = 0; i < sizeof(data); i++) {
    EEPROM.update(startAddress + i, *ptr++); // Save each byte using EEPROM.update()
  }
}

// Function to load a custom struct from EEPROM
void loadFromEEPROM(int startAddress, eepromStore &data) {
  byte *ptr = (byte*)(void*)&data; // Byte pointer to data
  for (unsigned int i = 0; i < sizeof(data); i++) {
    *ptr++ = EEPROM.read(startAddress + i); // Load each byte
  }
}
