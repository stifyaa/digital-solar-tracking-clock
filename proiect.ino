#include <RTClib.h>
#include <TimeLib.h>
#include <SolarCalculator.h>
#include <SoftwareSerial.h>
#include <TinyGPSPlus.h>
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Servo.h>
#include <math.h>

#define PI 3.14159265358979323846
#define DEG_TO_RAD 0.017453292519943295 
#define RAD_TO_DEG 57.29577951308232

Servo horizontal; 
int servoh = 0; 
int servoh_limit_high = 180;
int servoh_limit_low = 0;
 
Servo vertical;  
int servov = 90; 
int servov_limit_high = 90;
int servov_limit_low = 0;

int ldrtl = 0;
int ldrtr = 1;
int ldrbl = 2;
int ldrbr = 3;
const int light=200;

LiquidCrystal_I2C lcd(0x27, 16, 2);

RTC_DS3231 rtc;

SoftwareSerial ser(4,3);
TinyGPSPlus gps;

float latitude=46.7784;
float longitude=23.6172;
float alt=340;
int offset=round(longitude/15.0);

double azimuth[26], elevation[26];

double tranzit, sunrise, sunset;
int processed_day=-1, year, month, day, index;

double radius(double grade) {
  return grade * (M_PI / 180.0);
}

int calculate_day_of_the_year(int day, int month, int year) {
    int days_in_month[] = {31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31};
    
    // Verify if the year is leap
    if ((year % 4 == 0 && year % 100 != 0) || (year % 400 == 0)) {
        days_in_month[1] = 29;  
    }

    int day_from_month = day;
    for (int i = 0; i < month - 1; i++) {
        day_from_month += days_in_month[i];
    }

    return day_from_month;
}

float calculate_hour_angle(float azimuth_angle, float latitude, float solar_declination) {
  float sinA = sin(DEG_TO_RAD * azimuth_angle);
  float sinPhi = sin(DEG_TO_RAD * latitude);
  float sinDelta = sin(DEG_TO_RAD * solar_declination);
  float cosA = cos(DEG_TO_RAD * azimuth_angle);
  float cosPhi = cos(DEG_TO_RAD * latitude);

  float numerator = sinA * sinPhi - sinDelta;
  float denominator = cosA * cosPhi;
  return RAD_TO_DEG * acos(numerator / denominator);
}

void recalculate() {
  DateTime now = rtc.now();
  year=now.year();
  month=now.month();
  day=now.day();
  processed_day = day;

  calculate_sunrise_sunset(year, month, day, latitude, longitude, tranzit, sunrise, sunset);
  double local_sunrise=sunrise+offset;
  double local_sunset=sunset+offset;

  int seconds=0;
  int i=0;
  for(double time=local_sunrise; time<=local_sunset; time+=0.5)
  {
    int hour=(int)time;
    int minutes=(int)((time-hour)*60);
    double az, el;
    calculate_horizontal_coordinates(year, month, day, hour, minutes, seconds, latitude, longitude, az, el);
    azimuth[i]=az;
    elevation[i]=el;
    index=i;
    i++;
  }
}

void calculate_hour(int servo_azimuth, int servo_elevation) {
  int index_minim=-1, minim=9999;
  double close_azimuth, close_elevation, difference;
  int i;
  int day_of_the_year=calculate_day_of_the_year(day, month, year);
  float hour_angle;
  float solar_time, time_hours;
  int hours, minutes;

  for(i=0; i<index; i++)
  {
    difference=abs(azimuth[i]-servo_azimuth);
    if(difference<minim)
    {
      minim=difference;
      index_minim=i;
    }
  }

  if(index_minim!=-1)
    close_azimuth=azimuth[index_minim];

  index_minim=-1;
  minim=9999;

    for(i=0; i<index; i++)
  {
    difference=abs(elevation[i]-servo_elevation);
    if(difference<minim)
    {
      minim=difference;
      index_minim=i;
    }
  }
  if(index_minim!=-1)
    close_elevation=elevation[index_minim];

  float declination = 23.44 * sin(DEG_TO_RAD * (360.0 / 365.0 * (day_of_the_year + 10)));
  hour_angle= calculate_hour_angler(close_azimuth, latitude, declination);
  time_hours=hour_angle / 15.0;
  solar_time=time_hours + ((longitude - (15.0 * offset)) / 15.0);
  hours = (int)solar_time;                 
  minutes = (int)((solar_time - hours) * 60);

  Serial.print("Calculated hour: ");
  Serial.print(hours);
  Serial.print(":");
  Serial.println(minutes);

  lcd.setCursor(0, 0);
  lcd.print("Calculated hour: ");
  lcd.setCursor(0, 1);
  lcd.print(hours);
  lcd.print(":");
  lcd.print(minutes);
}
  
 void setup()
{
  Serial.begin(9600);
  Wire.begin();
  horizontal.attach(11);
  vertical.attach(10);
  horizontal.write(0);
  vertical.write(0);
  delay(3000);

  rtc.begin();

  DateTime now = rtc.now();
  year=now.year();
  month=now.month();
  day=now.day();

  lcd.init();
  lcd.backlight();
  lcd.setCursor(0, 0);
  lcd.print("RTC hour");
  lcd.setCursor(0, 1);
  lcd.print(now.hour(), DEC); 
  lcd.print(':');
  if (now.minute() < 10) {
    lcd.print("0"); 
  }

  recalculate();
}
 
void loop()
{
  int tl = analogRead(ldrtl);
  int tr = analogRead(ldrtr); 
  int bl = analogRead(ldrbl); 
  int br = analogRead(ldrbr);
 
  int dtime = 10; 
  int tol = 50; 
 
  int mt = (tl + tr) / 2; 
  int mb = (bl + br) / 2; 
  int ml = (tl + bl) / 2; 
  int mr = (tr + br) / 2; 
 
  int dvert = mt - mb; 
  int dhoriz = ml - mr;
 
 
  Serial.print(mt);
  Serial.print(" ");
  Serial.print(mb);
  Serial.print(" ");
  Serial.print(ml);
  Serial.print(" ");
  Serial.print(mr);
  Serial.print("   ");
  Serial.print(dtime);
  Serial.print("   ");
  Serial.print(tol);
  Serial.println(" ");
  
 
   
 if (-1*tol > dvert || dvert > tol)

  {
  if (mt > mb)
  {
    servov = --servov;
     if (servov <= servov_limit_low)
     {
      servov = servov_lmit_low;
     }
  }
  else if (mt < mb)
  {
    servov= ++servov;
    if (servov >= servov_limit_high)
  {
    servov = servov_limit_high;
  }
  }
  vertical.write(servov);
  }
 

  if (-1*tol > dhoriz || dhoriz > tol)
  {
  if (ml > mr)
  {
    servoh = --servoh;
    if (servoh <= servoh_limit_low)
    {
    servoh = servoh_limit_low;
    }
  }
  else if (ml < mr)
  {
    servoh = ++servoh;
     if (servoh >= servoh_limit_high)
     {
     servoh = servoh_limit_high;
     }
  }
  
  horizontal.write(servoh);
  }
   delay(dtime);

 while (ser.available() > 0) {
    gps.encode(ser.read());  
    
    if (gps.location.isUpdated()) {
      latitude = gps.location.lat();
      longitude = gps.location.lng();
      alt = gps.altitude.meters();
      offset=round(longitude/15.0);
    }
 }

  int servo_azimuth, servo_elevation;
  servo_azimuth=90+servoh;
  servo_elevation=90-servov;
  DateTime now = rtc.now();

  if(ldrtl>light && ldrtr>light && ldrbr>light && ldrbl>light)
  {
    lcd.setCursor(0, 0);
    lcd.print("RTC hour");
    lcd.setCursor(0, 1);  
    lcd.print(now.hour(), DEC); 
    lcd.print(':');
    if (now.minute() < 10) 
      lcd.print("0"); 
  }
  else
  {
    calculate_hout(servo_azimuth, servo_elevation);
    if (now.day() != processed_day) {
      recalculate();
  }
 
  }
 }