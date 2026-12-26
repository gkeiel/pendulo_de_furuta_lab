#include <Encoder.h>
#include <TimerOne.h>
#include <HILcom.h>
#include <string.h>
#include <stdlib.h>
#define IN1 10
#define IN2 9

Encoder enc1(3, 2);   // ângulo do braço
Encoder enc2(18, 19); // ângulo da base

// parâmetros gerais
const float t_s   = 0.002f;   // período de amostragem
const bool flag_s = true;     // flag comunicação
volatile bool flag_i = false; // flag interrupção

// parâmetros da planta
const float m = 0.03f;   // massa (kg)
const float l = 0.10f;   // centro de massa (m)
const float J = 0.0002f; // inércia (kg.m²)
const uint16_t k_E = 1300;

// parâmetros PID
const uint16_t k_p = 6000;
const uint16_t k_i = 1000;
const uint16_t k_d = 1000;
const uint8_t    p = 10;

// variáveis planta
float theta_1  = 0;
float theta_2  = 0;
float theta_1a = 0;
float theta_2a = 0;
float omega_1  = 0;

// variáveis pid
float r, e, e_a, u, u_da, u_ia;
uint8_t cont_serial = 0;

const uint8_t n_estado = 3;
float hil_estado[n_estado] = {};
HIL hil;


// função para interrupção do Timer1
void Timer1_ISR(void)
{
  flag_i = true;
}

void medicao()
{
  theta_1a = theta_1;
  theta_2a = theta_2;
  theta_1  = (enc1.read()*0.25*0.001667)*6.28 +3.14; //conta borda subida e descida de cada canal (0.25) e 600 pulsos (0.001667)
  theta_2  = (enc2.read()*0.00049603174)*6.28;

  float v_y  = (theta_1 -theta_1a)/t_s;
  if(isnan(v_y)) v_y = 0;
  omega_1 = omega_1*(1 -t_s*p) +v_y*t_s*p; // FPB
}

void parar()
{
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);
  u = 0;
  e = 0;
  u_ia = 0;
  u_da = 0;
  e_a  = 0;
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

void swing_up()
{
  // controle baseado na energia
  float E = 0.5*J*omega_1*omega_1 +m*9.81*l*(cos(theta_1) -1); // energias cinética +potencial
  u = k_E*E*omega_1*cos(theta_1);

  // limita sinal de controle
  if(u >  255) u =  255;
  if(u < -255) u = -255;

  //acionar_motor();
}

void controle()
{
  // erro de seguimento
  e = r -theta_1;

  // sinal de controle PID discretização Euler
  float u_p = k_p*e;
  float u_i = u_ia +k_i*t_s*e;
  float u_d = (u_da +k_d*p*(e-e_a))/(1+p*t_s);
  u_i = constrain(u_i, -200.0, 200.0);
  u   = u_p +u_i +u_d;

  // limita sinal de controle
  u = -constrain(u, -255.0, 255.0);
  //acionar_motor();

  u_ia = u_i;
  u_da = u_d;
  e_a  = e;
}

void setup()
{
  // inicialização de variáveis
  r    = 0;
  u_ia = 0;
  u_da = 0;
  e_a  = 0;

  // define pinos como saídas
  pinMode(IN1, OUTPUT);
  pinMode(IN2, OUTPUT);
  digitalWrite(IN1, LOW);
  digitalWrite(IN2, LOW);

  // inicia comunicação serial
  Serial.begin(115200);

  // define HIL
  hil.set(n_estado);

  // inicia interrupção
  Timer1.initialize(t_s*1000000); // transforma t_s (s) para microssegundos (us)
  Timer1.attachInterrupt(Timer1_ISR);
}

void loop()
{
  if (!flag_i) return;
  flag_i = false;

  //medicao();
  if (hil.receive(hil_estado))
  {
    theta_1a = theta_1;
    theta_2a = theta_2;
    theta_1  = hil_estado[0];
    theta_2  = hil_estado[1];
    omega_1 = omega_1*(1 -t_s*p) +hil_estado[2]*t_s*p;
  }
  else
  {
    parar();
  }
  if(theta_1 > -0.35 && theta_1 < 0.35) controle();
  else swing_up();
  hil.send(u);
}
