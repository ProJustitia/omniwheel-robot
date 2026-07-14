#include <Arduino.h>
#include <math.h>

#define M4_PWM_R 15
#define M4_PWM_L 2
#define M1_PWM_R 16
#define M1_PWM_L 4
#define M3_PWM_R 5
#define M3_PWM_L 17
#define M2_PWM_R 18
#define M2_PWM_L 19

const int maxPWM = 255;

#define DEBUG_IK 0
#define DEBUG_IK_THROTTLE 20  

#if DEBUG_IK
unsigned long debugCounter = 0;
#endif

void setMotor(int motor, int speed) {
    int pwmR = (speed > 0) ? speed : 0;
    int pwmL = (speed < 0) ? -speed : 0;
    if (pwmR > maxPWM) pwmR = maxPWM;
    if (pwmL > maxPWM) pwmL = maxPWM;

    switch(motor) {
        case 1: analogWrite(M1_PWM_R, pwmR); analogWrite(M1_PWM_L, pwmL); break;
        case 2: analogWrite(M2_PWM_R, pwmR); analogWrite(M2_PWM_L, pwmL); break;
        case 3: analogWrite(M3_PWM_R, pwmR); analogWrite(M3_PWM_L, pwmL); break;
        case 4: analogWrite(M4_PWM_R, pwmR); analogWrite(M4_PWM_L, pwmL); break;
    }
}

void Inverse_Kinematics(double Vx, double Vy, double W) {
    double M1 = Vx - Vy - W; // Motor 1 (Depan Kiri)
    double M2 = Vx + Vy + W; // Motor 2 (Depan Kanan)
    double M3 = Vx + Vy - W; // Motor 3 (Belakang Kiri)
    double M4 = Vx - Vy + W; // Motor 4 (Belakang Kanan)

    double maxVal = max(fabs(M1), max(fabs(M2), max(fabs(M3), fabs(M4))));
    if (maxVal > maxPWM) {
        M1 = M1 / maxVal * maxPWM;
        M2 = M2 / maxVal * maxPWM;
        M3 = M3 / maxVal * maxPWM;
        M4 = M4 / maxVal * maxPWM;
    }

#if DEBUG_IK
    debugCounter++;
    if (debugCounter % DEBUG_IK_THROTTLE == 0) {
        Serial.printf("IK -> Vx:%.1f Vy:%.1f W:%.1f | M1:%.0f M2:%.0f M3:%.0f M4:%.0f\n",
                      Vx, Vy, W, M1, M2, M3, M4);
    }
#endif

    setMotor(1, (int)M1);
    setMotor(2, (int)M2);
    setMotor(3, (int)M3);
    setMotor(4, (int)M4);
}

void setup() {
    Serial.begin(115200);

    pinMode(M1_PWM_R, OUTPUT); pinMode(M1_PWM_L, OUTPUT);
    pinMode(M2_PWM_R, OUTPUT); pinMode(M2_PWM_L, OUTPUT);
    pinMode(M3_PWM_R, OUTPUT); pinMode(M3_PWM_L, OUTPUT);
    pinMode(M4_PWM_R, OUTPUT); pinMode(M4_PWM_L, OUTPUT);

    setMotor(1, 0);
    setMotor(2, 0);
    setMotor(3, 0);
    setMotor(4, 0);

    Serial.println("ESP Ready for Serial Control");
}

String inputString = "";
boolean stringComplete = false;

void loop() {
    String latestPacket = "";
    boolean gotPacket = false;

    while (Serial.available()) {
        char inChar = (char)Serial.read();
        if (inChar == '<') {
            inputString = "";
        } else if (inChar == '>') {
            latestPacket = inputString; 
            gotPacket = true;
            inputString = "";
        } else {
            inputString += inChar;
        }
    }

    if (gotPacket) {
        int firstComma = latestPacket.indexOf(',');
        int secondComma = latestPacket.indexOf(',', firstComma + 1);

        if (firstComma > 0 && secondComma > 0) {
            String sX = latestPacket.substring(0, firstComma);
            String sY = latestPacket.substring(firstComma + 1, secondComma);
            String sW = latestPacket.substring(secondComma + 1);

            sX.trim(); sY.trim(); sW.trim();

            int rawX = sX.toInt();
            int rawY = sY.toInt();
            int rawW = sW.toInt();

            double Vy = (double)(rawX - 127); 
            double Vx = (double)(rawY - 127); 
            double W  = (double)(rawW - 127); 

            if (abs(Vx) < 10) Vx = 0;
            if (abs(Vy) < 10) Vy = 0;
            if (abs(W)  < 10) W  = 0;

            Inverse_Kinematics(Vx, Vy, W);
        }
    }
}
