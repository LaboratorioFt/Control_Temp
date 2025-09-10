
#include <PID_v1.h>
#include <temp_driver.h>
#include <TrmtSensorV4.h>


///////PINES DE LA NEXTION//////
#define TrX 18
#define ReX 19
byte data_recibida[15];//para comunicacion con nextion


///////PINES DEL DRIVER//////
#define RPWM 3//salida pwm
#define LPWM 2//salida pwm
#define SWICHT_ON_OFF 4 //salida digital Enable\Disable drivers
/////////CONTRUCTOR DEL DIVER_1/////
temp_driver riseup(RPWM,LPWM);


///////PINES LECTURA TERMISTORES//////
#define CSP_0 42 //Pin de comunicación esclavo 
#define DP_0 43 //Pin de comunicación datos
#define CSP_1 40 //Pin de comunicación esclavo
#define DP_1 41//Pin de comunicación datos

/////////CONTRUCTOR DEL TERMISTOR/////
TrmtSensorV4 sensor_0(CSP_0, DP_0, New_100K_T0);
TrmtSensorV4 sensor_1(CSP_1, DP_1, New_100K_T1);


////////CONSTANTES PID/////////////                                            
#define tiempoCiclo 100
double Input,Output;// Define Variables 
double Setpoint;
double Kp = 2.4,Ki =  0.05,Kd =  5.0;
//double Kp = 2.394926064884417 ,Ki =  0.03576913663191129 ,Kd =  14.03198933668664;// sintonia lambda nuevo termistor
unsigned long respuestaUltimaTemperatura = 0;
unsigned long lastPIDCalculation = 0;
//float prevTemperature = -9999.0;

/////////CONTRUCTOR DEL PID/////
PID myPID(&Input, &Output, &Setpoint, Kp, Ki, Kd, DIRECT);


////////////CONSTANTES DE TEMPERATURA////////////////////////
int Temp = 0;
float temperatura_0=0;
float temperatura_1=0;
volatile int stps=10;
volatile float avrg_temp_0[10];
volatile float avrg_temp_1[10];


///////////////////////////////////////////////////////////////////////////////////////////////////////////////////
// Variables para la transición suave del setpoint
float targetSetpoint; // Nuevo setpoint deseado
float intermediateSetpoint; // Setpoint intermedio
unsigned long lastSetpointChange = 0; // Tiempo del último cambio de setpoint
const unsigned long setpointInterval = 60000; // Intervalo de 1 minuto (en milisegundos)
bool isSetpointTransitioning = false; // Bandera para indicar si hay una transición en curso
///////////////////////////////////////////////////////////////////////////////////////////////////////////////////
int pos=0;

void setup(){
  Serial.begin(9600);//Comunicación con la laptop
  Serial1.begin(9600);//Comunicación con la nextion
  sensor_0.begin();  //Inicia comunicación con ADS 1220 para lectura de termistor
  sensor_1.begin();  //Inicia comunicación con ADS 1220 para lectura de termistor

  //Inicializa los modos de los pines de los drivers
  pinMode(SWICHT_ON_OFF,OUTPUT);//PIN para habilitar DRIVER
  digitalWrite(SWICHT_ON_OFF,0);//Se inicializa DRIVER en OFF

  ////////////////////////PID//////////////////
  ////////se llena el arreglo del moving average////
  for (int i=0;i<stps;i++)
  {
    avrg_temp_0[i]=sensor_0.lecture();//Temperatura de la peltier
    avrg_temp_1[i]=sensor_1.lecture();//Temperatura ambiente
  }
  ////////////////////////////////////////////////////////////////////////
  if(sensor_0.lecture()-trunc(sensor_0.lecture())>=0.5)
  {
    Setpoint = ceil(sensor_0.lecture());
  }
  else
  {
    Setpoint = trunc(sensor_0.lecture());///Se toma la lectura de la temperatura para SETPOINT para PID                              
  }
  
  targetSetpoint = Setpoint;
  intermediateSetpoint = Setpoint;
  
  myPID.SetOutputLimits(-255, 255);                           
  myPID.SetSampleTime(tiempoCiclo);
  myPID.SetMode(AUTOMATIC);     

  //Serial.println(tiempoCiclo);
  delay(1000);                                  
} 

//////////////////////////////////////////////////////////////////////////////////////////////////
void loop()
{
  if (millis() - respuestaUltimaTemperatura >= tiempoCiclo) 
  {
      temperatura_0 = sensor_0.lecture();/////Se obtiene la temperatura actual para PELTIER
      temperatura_1 = sensor_1.lecture();/////Se obtiene la temperatura actual para AMBIENTE

      float temperatura_media_0 = avrg_moving(avrg_temp_0,temperatura_0,stps);//se le aplica moving average a la lectura anterior
      float temperatura_media_1 = avrg_moving(avrg_temp_1,temperatura_1,stps);//se le aplica moving average a la lectura anterior
/////////////////////////////////////////////////////////////////
      // Verificar si hay una transición en curso
      if (isSetpointTransitioning) 
      {
        // Si ha pasado 1 minuto desde el último cambio de setpoint
        if (millis() - lastSetpointChange >= setpointInterval) 
        {
          // Incrementar el setpoint intermedio en 1 grado
          if (intermediateSetpoint < targetSetpoint) 
          {
            intermediateSetpoint += 1.0;
          }
          else if (targetSetpoint < intermediateSetpoint) 
          {
            // Si el target es menor, decrementar
            intermediateSetpoint -= 1.0;
          } 
           
          Setpoint = intermediateSetpoint; // Actualizar el setpoint del PID
          lastSetpointChange = millis(); // Reiniciar el temporizador
          
          if (intermediateSetpoint == targetSetpoint) 
          {
            // Si se alcanzó el setpoint deseado, finalizar la transición
            isSetpointTransitioning = false;
          }
        }
      }
/////////////////////////////////////////////////////////////////    
      /////////////////////////////////
      if(Serial1.available()>0)//Detecta si NEXTION manda datos
      {
        double discriminante=Set_point_on_off();//Pasa valores de NEXTION
        pos=int(discriminante);
    
        if(pos==0 || pos==1)
        {
          //digitalWrite(SWICHT_ON_OFF,pos);
          digitalWrite(SWICHT_ON_OFF,1);
        }
        else
        {
          // Verificar si el nuevo setpoint tiene una diferencia mayor a 2 grados
          if (abs(discriminante - Setpoint) > 2.0) 
          {
            targetSetpoint = discriminante; // Guardar el nuevo setpoint deseado
            intermediateSetpoint = Setpoint; // Iniciar desde el setpoint actual
            isSetpointTransitioning = true; // Activar la transición
            lastSetpointChange = millis(); // Iniciar el temporizador
          }
          else
          {
            // Si la diferencia es menor o igual a 2 grados, cambiar directamente
            Setpoint = discriminante;
          }
        }
      }

     ////////////////seccion PID////////////
      Input = (double)temperatura_media_0;
      myPID.Compute();
      lastPIDCalculation = millis();    

      formato_temperatura_T_muestra(temperatura_media_0);//Manda temperatura a la NEXTION
      formato_temperatura_T_ambiente(temperatura_media_1);//Manda temperatura a la NEXTION
      formato_tSP(intermediateSetpoint);//Manda tSP a la NEXTION

      //Serial.print(lastPIDCalculation);
      //Serial.print(",");
      Serial.print(intermediateSetpoint);
      Serial.print(",");
      // //Serial.print(Output);
      // Serial.print(",");
      Serial.print(targetSetpoint);
      Serial.print(",");
      Serial.println(temperatura_media_0);
     
      respuestaUltimaTemperatura = millis();
  }
  control();/////funcion para imprimir PWM en peltier
}

//////////////////////////////////////////////////////////////////////////////////////////////////
double Set_point_on_off()
{
  int size;
  int inicio=0;
  int fin=0;
  char end = 0xff;
  char begin = 'p';

  while( Serial1.available()>0 )
  {
    size = Serial1.readBytesUntil('\n',data_recibida,15);//Tamaño del buffer que manda la NEXTION, el buffer se "guarda en data_recibida"
    String s=(char*)data_recibida;//Se convierten los CHAR a STRING

    if(size==5)//Tamaño del ON/OFF
    {
      //Serial.println(data_recibida[0]);
      double switch_value=data_recibida[0];
      return switch_value;
    }
    else if(size>7)//Tamaño del SETPOINT
    { 
      for(int i=0;i<size;i++)
      {
        if(s[i]==begin)
        {
          inicio=i+1;
        }
        if(s[i]==end & inicio!=0)
        {
          fin=i-1;
          break;
        }
      }

      String s1;
    
      for(int j=inicio;j<=fin;j++)
      {
        s1.concat(s[j]);
      }
      //Serial.println(s1);
      double sp=s1.toDouble();
      //Serial.print(sp);
      //Serial.print(",");
      return sp;
    }  
  }
  Serial1.flush();
}

////////////////////////////////
void formato_temperatura_T_ambiente(double temp_to_nextion)
{
  //Serial.print(temp_to_nextion);
  //Serial.print(",");

  Serial1.print(F("t_ambiente.txt=\""));
  Serial1.print(temp_to_nextion);
  //Serial1.print(" °C");
  Serial1.print(F("\""));
  Serial1.write(0xff);
  Serial1.write(0xff);
  Serial1.write(0xff);
}

void formato_temperatura_T_muestra(double temp_to_nextion)
{
  //Serial.println(temp_to_nextion);
 
  Serial1.print(F("t_muestra.txt=\""));
  Serial1.print(temp_to_nextion);
  //Serial1.print(" °C");
  Serial1.print(F("\""));
  Serial1.write(0xff);
  Serial1.write(0xff);
  Serial1.write(0xff);
}

void formato_tSP(double temp_to_nextion)
{
  //Serial.println(temp_to_nextion);
 
  Serial1.print(F("tSP.txt=\""));
  Serial1.print(temp_to_nextion);
  //Serial1.print(" °C");
  Serial1.print(F("\""));
  Serial1.write(0xff);
  Serial1.write(0xff);
  Serial1.write(0xff);
}

//////////////////funciones PID///////////////////////////////////////////////////////////////////
float avrg_moving(float avr[],float in,int steps)
{
  for(int i=0 ; i<steps-1 ; i++)
  {
    float swp=avr[i+1];
    avr[i]=swp;
  }

  avr[steps-1]=in;
  float med=0.0;

  for(int i=0 ; i<steps ; i++)
  {
    med=med + avr[i];
  }

  med=med/steps;

  return med;
}

////////////////////////////////////////////////////
void control() {
    if (Output>=0)
    {
      riseup.rise_L(Output);//Calienta
    }
    else
    {
      riseup.rise_R((-1)*Output);//Enfria
    }
}

