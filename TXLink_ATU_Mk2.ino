#include <EEPROM.h>

#define C0pin A0
#define C1pin A1
#define C2pin A2
#define C3pin A3
#define C4pin A4
#define C5pin A5
#define C6pin 11      //A6 and A7 not output pins
#define CIOpin 12

#define L0pin 2
#define L1pin 3
#define L2pin 4
#define L3pin 5
#define L4pin 6
#define L5pin 7
#define L6pin 8
#define Lminpin  9   //shorts L4pin, L5pin, L6pin to reduce strays on low L values

#define PWM_PWRpin 10
#define holdDuty 160

#define S 0     //C on Source side (inductors)
#define L 1     //C on Load side (caps)

const String strSL[] = {"S", "L"}; 

const int Cpins[] = {C6pin, C5pin, C4pin, C3pin, C2pin, C1pin, C0pin};
const long Cvalues[] = {1000, 470, 220, 100, 47, 22, 10};

const int Lpins[] = {L6pin, L5pin, L4pin, L3pin, L2pin, L1pin, L0pin};
const long Lvalues[] = {2000, 965, 475, 225, 100, 60, 30};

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
struct defTune {long Fmin; long Fmax; long Lval; long Cval; int SLval;};

const defTune TuneBase0[] = {7000000, 7200000, 1765, 769, L,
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

const defTune TuneBase1[] = {7000000, 7200000, 1765, 769, L,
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

String strCommand = "";       //build commands one char at a time


void setup() {
  // put your setup code here, to run once:

  Serial.begin(115200);
  //while (!Serial) ;
  Serial.println("{~ATU2}");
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
  //TCCR1B = (TCCR1B & 0b11111000) | 0x01;  // Timer1 prescaler 1 -> ~31.4 kHz (D9 & D10)
  TCCR1B = (TCCR1B & 0b11111000) | 0x02;   // /8 → ~3.9 kHz
  //analogWrite(PWM_PWRpin, 10);              // e.g. ~160 for ~63% from 14.3 V
  digitalWrite(PWM_PWRpin, 1);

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
    for (int i = 0; i < ndefTune; i++)
    {
      last.Tune[0][i] = TuneBase0[i];
      last.Tune[1][i] = TuneBase1[i];
    }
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
  String nextStrChar = "";

  while (Serial.available())
  {
    nextStrChar = "";
    nextChar = Serial.read();

    nextStrChar = String(nextChar);
    Serial.print(nextStrChar);
    if (nextStrChar == "{")
    {
      strCommand = "";
    }
    else if (nextStrChar ==  "}")
    {  
      if (strCommand == "f")
      {
        //"f" with no number - use current freq
        FindTune(nCurFreq, CurTuneBank, true);
        strCommand = "";        
      }
      else if (strCommand.startsWith("f"))     //TX frequency
      {
        //new frequency complete
        String Freq = strCommand.substring(1);
        long nFreq = Freq.toInt();
        FindTune(nFreq, CurTuneBank, false);
        strCommand = "";
      }
      else if (strCommand.startsWith("b"))
      {
        //swap current tune bank
        CurTuneBank == 0 ? CurTuneBank = 1: CurTuneBank = 0;
        FindTune(nCurFreq, CurTuneBank, true);    //reset from new last.Tune bank
        strCommand = "";
      }               
      else if (strCommand.startsWith("r"))
      {
        //reset to the base tune set
        for (int i = 0; i < ndefTune; i++)
        {
          last.Tune[0][i] = TuneBase0[i];
          last.Tune[1][i] = TuneBase1[i];
        }
        FindTune(nCurFreq, CurTuneBank, true);   //reset current settings
      }
      else if (strCommand.startsWith("i"))
      {
        ReqSL = S;
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand.startsWith("o"))
      {
        ReqSL = L;
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand.startsWith("c"))
      {
        ReqC = strCommand.substring(1).toInt();
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand.startsWith("l"))
      {
        ReqL = strCommand.substring(1).toInt();
        incrC = 0;
        incrL = 0;
        incrCL = true;
        SetAll();
      }
      else if (strCommand.startsWith("+c"))
      {
        ReqC = bToC(++bCurC);
        Serial.println(ReqC);
        SetAll();
      }
      else if (strCommand.startsWith("-c"))
      {
        ReqC = bToC(--bCurC);
        SetAll();
      }
      else if (strCommand.startsWith("+l"))
      {
        ReqL = bToL(++bCurL);
        SetAll();
      }
      else if (strCommand.startsWith("-l"))
      {
        ReqL = bToL(--bCurL);
        SetAll();
      }
      else if (strCommand.startsWith("?"))
      {
        SetAll();
      }
      else if (strCommand.startsWith("s"))
      {
        //update last.Tune data to current settings and save
        //find freq index
        for (int i = 0; i < ndefTune; i++)
        {
          if (nCurFreq >= last.Tune[CurTuneBank][i].Fmin && nCurFreq <= last.Tune[CurTuneBank][i].Fmax)
          {
              //found it
              last.Tune[CurTuneBank][i].Lval = ReqL;
              last.Tune[CurTuneBank][i].Cval = ReqC;
              last.Tune[CurTuneBank][i].SLval = ReqSL;

              if (last.Tune[CurTuneBank][i].Fmin == 0)   //special case of pass through
              {
                last.Tune[CurTuneBank][i].Lval = 0;
                last.Tune[CurTuneBank][i].Cval = 0;
                last.Tune[CurTuneBank][i].SLval = L;
              }

              //update eprom where required
              saveToEEPROM(0, last);
              Serial.print("F ="); Serial.print(nCurFreq); Serial.println(" current saved in eeprom");
              break;
          }
        }
      }
      else if (strCommand.startsWith("p"))
      {
        //print out stored settings
        Serial.println(); Serial.print("TuneBank = "); Serial.println(CurTuneBank);
        for (int i = 0; i < ndefTune; i++)
        {
         
         Serial.print(last.Tune[CurTuneBank][i].Fmin);
         Serial.print(", "); Serial.print(last.Tune[CurTuneBank][i].Fmax);
         Serial.print(", "); Serial.print(last.Tune[CurTuneBank][i].Lval);
         Serial.print(", "); Serial.print(last.Tune[CurTuneBank][i].Cval);
         Serial.print(", "); Serial.print(strSL[last.Tune[CurTuneBank][i].SLval]);
         if (i < ndefTune - 1) {Serial.print(",");}
         Serial.println("");
        }
      }
      strCommand = "";
    }
    else
    {
      //add next char to string
      strCommand = strCommand + nextStrChar;
    }
  }
}

bool FindTune(long Freq, int TuneBank, bool setAlways)
{
  for (int i = 0; i < ndefTune; i++)
  {
    if (Freq >= last.Tune[TuneBank][i].Fmin && Freq <= last.Tune[TuneBank][i].Fmax)
    {
      //band found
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
  Serial.print(Freq); Serial.println(" not found");
  return false;
}

void SetAll()
{
      Serial.print("f = "); Serial.println(nCurFreq);
      Serial.print("b = "); Serial.println(CurTuneBank);
      SetL(ReqL, incrL);
      SetC(ReqC, incrC, ReqSL);
    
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
      digitalWrite(Cpins[i], bitRead(b, 6 - i));
      actual = actual + Cvalues[i] * bitRead(b, 6 - i);
    }
    digitalWrite(CIOpin, SL);
    
    bCurC = b;
    CurC = actual;
    Serial.print("C = "); Serial.print(b, BIN); Serial.print(" "); Serial.print(actual); Serial.print(" "); Serial.println(strSL[SL]);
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
    
    //set pins
    for (i = 0; i < 7; i++)
    {
      digitalWrite(Lpins[i], bitRead(b, 6 - i));
      actual = actual + Lvalues[i] * bitRead(b, 6 - i);
    } 

    bCurL = b;
    CurL = actual;
    Serial.print("L = "); Serial.print(b, BIN); Serial.print(" "); Serial.println(actual);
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
