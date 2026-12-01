//permanently set servo id

#include <SCServo.h>

#define S_RXD 44
#define S_TXD 43

SMS_STS st;
int ID_ChangeFrom = 1;   // The original ID of the servo whose ID is to be changed. The factory default is 1
int ID_Changeto      = 3;   // The new ID
void setup() {
  Serial1.begin(1000000, SERIAL_8N1, S_RXD, S_TXD);
  st.pSerial = &Serial1;
  while(!Serial1) {}

  st.unLockEprom(ID_ChangeFrom); //Unlock EPROM-SAFE
  st.writeByte(ID_ChangeFrom, SMS_STS_ID, ID_Changeto);//Change ID
  st.LockEprom(ID_Changeto); // EPROM-SAFE locked
}

void loop() {
}
