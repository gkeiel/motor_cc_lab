#include <TimerOne.h>
#include <HILcom.h>
#define IN1 10
#define IN2 9

const float t_s    = 0.002f;
const float A      = 90.0f*(PI/180.0f);
const float T_REF  = 10.0f;
const uint16_t k_p = 80;
const uint16_t k_i = 0;
const uint16_t k_d = 15;
const uint8_t p    = 10;

float theta_1  = 0.0f;
float theta_1a = 0.0f;
float omega_1  = 0.0f;
float t_ref    = 0.0f;
float r    = 0.0f;
float e    = 0.0f;
float e_a  = 0.0f;
float u    = 0.0f;
float u_da = 0.0f;
float u_ia = 0.0f;
volatile bool flag_i = false;

const uint8_t n_estado = 2;
float hil_estado[n_estado] = {};
HIL hil;


void parar()
{
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  u     = 0.0f;
  e     = 0.0f;
  u_ia  = 0.0f;
  u_da  = 0.0f;
  e_a   = 0.0f;
  t_ref = 0.0f;
}

void Timer1_ISR()
{
  flag_i = true;
}

void medicao()
{
  theta_1a = theta_1;
  const float scale_fact = 450.0f/128.0f;
  theta_1 = (analogRead(A0) -511)*scale_fact*(PI/180.0f);
  const float velocidade = (theta_1-theta_1a)/t_s;
  omega_1 = omega_1*(1.0f -t_s*p) +velocidade*t_s*p;
}

void referencia()
{
  t_ref += t_s;
  if (t_ref >= T_REF) t_ref -= T_REF;
  r = A*sinf(2.0f*PI*t_ref/T_REF);
}

void acionar_motor()
{
  if (u < 0.0f)
  {
    digitalWrite(IN1, LOW);
    analogWrite(IN2, -u);
  }
  else if (u > 0.0f)
  {
    analogWrite(IN1, u);
    digitalWrite(IN2, LOW);
  }
  else
  {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
  }
}

void controle()
{
  referencia();
  e = r -theta_1;

  float u_p = k_p*e;
  float u_i = u_ia +k_i*t_s*e;
  float u_d = (u_da +k_d*p*(e -e_a))/(1.0f +p*t_s);
  u_i = constrain(u_i, -200.0f, 200.0f);
  u   = constrain(u_p +u_i +u_d, -255.0f, 255.0f);

  acionar_motor();
  u_ia = u_i;
  u_da = u_d;
  e_a  = e;
}

void setup()
{
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);

  Serial.begin(115200);

  hil.set(n_estado);

  Timer1.initialize(static_cast<unsigned long>(t_s*1000000));
  Timer1.attachInterrupt(Timer1_ISR);
}

void loop()
{
  if (!flag_i) return;
  flag_i = false;
    
  medicao();
  if (hil.receive(hil_estado))
  {
    theta_1a = theta_1;
    theta_1  = hil_estado[0];
    omega_1  = hil_estado[1];
  }
  else
  {
    parar();
  }
  controle();
  hil.send(u);
}