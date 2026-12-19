#include <Encoder.h>
#include <TimerOne.h>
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
const uint16_t k_E = 1500;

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
float v_yF     = 0;

// variáveis pid
float r, e, e_a, u, u_da, u_ia;
uint8_t cont_serial = 0;

// HIL over USB serial. In HIL mode the browser provides virtual states and
// the Nano keeps both motor-driver pins low while returning PWM telemetry.
bool modo_hil = true; // safe default
bool estado_hil_valido = false;
bool hil_protocolo_binario = false;
bool comando_serial_ativo = false;
float hil_theta_1 = 0;
float hil_theta_2 = 0;
float hil_v_yF    = 0;
unsigned long hil_ultimo_estado_ms = 0;
char serial_buffer[80];
uint8_t serial_indice = 0;
uint8_t hil_rx_estado = 0;
uint8_t hil_rx_indice = 0;
uint8_t hil_rx_payload[7];
void parar();


// função para interrupção do Timer1
void Timer1_ISR(void)
{
  flag_i = true;
}

void medicao()
{
  if(modo_hil)
  {
    theta_1a = theta_1;
    theta_2a = theta_2;
    theta_1  = hil_theta_1;
    theta_2  = hil_theta_2;
    v_yF     = hil_v_yF;
    return;
  }

  theta_1a = theta_1;
  theta_2a = theta_2;
  theta_1  = (enc1.read()*0.25*0.001667)*6.28 +3.14; //conta borda subida e descida de cada canal (0.25) e 600 pulsos (0.001667)
  theta_2  = (enc2.read()*0.00049603174)*6.28;

  float v_y  = (theta_1 -theta_1a)/t_s;
  if(isnan(v_y)) v_y = 0;
  v_yF = v_yF*(1 -t_s*p) +v_y*t_s*p; // FPB
}

void acionar_motor()
{
  if(modo_hil)
  {
    digitalWrite(IN1, LOW);
    digitalWrite(IN2, LOW);
    return;
  }

  if(u < 0)
  {
    digitalWrite(IN1, LOW);
    analogWrite(IN2, -u);
  }
  else if(u > 0)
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
  float E = 0.5*J*v_yF*v_yF +m*9.81*l*(cos(theta_1) -1); // energias cinética +potencial
  u = -k_E*E*v_yF*cos(theta_1);

  // limita sinal de controle
  if(u >  255) u =  255;
  if(u < -255) u = -255;

  acionar_motor();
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
  acionar_motor();

  u_ia = u_i;
  u_da = u_d;
  e_a  = e;
}

void comunicacao()
{
  Serial.print(r, 2);
  Serial.print(" ");
  Serial.print(theta_1, 2);
  Serial.print(" ");
  Serial.print(e, 2);
  Serial.print(" ");
  Serial.println(u/255.0, 2);
  Serial.print(" ");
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

void processar_comando_serial(char *linha)
{
  if(strcmp(linha, "MODE,HIL") == 0)
  {
    modo_hil = true;
    estado_hil_valido = false;
    hil_protocolo_binario = true;
    hil_rx_estado = 0;
    parar();
    Serial.println("HIL_READY");
    return;
  }

  if(strcmp(linha, "MODE,REAL") == 0)
  {
    modo_hil = false;
    estado_hil_valido = false;
    hil_protocolo_binario = false;
    parar();
    Serial.println("REAL_READY");
    return;
  }
}

void processar_pacote_hil()
{
  uint8_t checksum = 0;
  for(uint8_t i = 0; i < 6; i++) checksum ^= hil_rx_payload[i];
  if(checksum != hil_rx_payload[6]) return;

  int16_t theta_1_mrad = (int16_t)(((uint16_t)hil_rx_payload[1] << 8) | hil_rx_payload[0]);
  int16_t theta_2_mrad = (int16_t)(((uint16_t)hil_rx_payload[3] << 8) | hil_rx_payload[2]);
  int16_t velocidade_centi = (int16_t)(((uint16_t)hil_rx_payload[5] << 8) | hil_rx_payload[4]);
  hil_theta_1 = theta_1_mrad * 0.001f;
  hil_theta_2 = theta_2_mrad * 0.001f;
  hil_v_yF = velocidade_centi * 0.01f;
  estado_hil_valido = true;
  hil_ultimo_estado_ms = millis();
}

void receber_serial()
{
  while(Serial.available() > 0)
  {
    uint8_t caractere = Serial.read();

    if(hil_protocolo_binario)
    {
      if(comando_serial_ativo)
      {
        if(caractere == '\r') continue;
        if(caractere == '\n')
        {
          serial_buffer[serial_indice] = '\0';
          processar_comando_serial(serial_buffer);
          serial_indice = 0;
          comando_serial_ativo = false;
        }
        else if(serial_indice < sizeof(serial_buffer) - 1)
        {
          serial_buffer[serial_indice++] = (char)caractere;
        }
        else
        {
          serial_indice = 0;
          comando_serial_ativo = false;
        }
        continue;
      }

      if(hil_rx_estado == 0)
      {
        if(caractere == 0xA5) hil_rx_estado = 1;
        else if(caractere == 'M')
        {
          serial_buffer[0] = 'M';
          serial_indice = 1;
          comando_serial_ativo = true;
        }
      }
      else if(hil_rx_estado == 1)
      {
        if(caractere == 0x5A) { hil_rx_estado = 2; hil_rx_indice = 0; }
        else hil_rx_estado = caractere == 0xA5 ? 1 : 0;
      }
      else
      {
        hil_rx_payload[hil_rx_indice++] = caractere;
        if(hil_rx_indice >= sizeof(hil_rx_payload))
        {
          processar_pacote_hil();
          hil_rx_estado = 0;
          hil_rx_indice = 0;
        }
      }
      continue;
    }

    char caractere_texto = (char)caractere;
    if(caractere_texto == '\r') continue;
    if(caractere_texto == '\n')
    {
      serial_buffer[serial_indice] = '\0';
      if(serial_indice > 0) processar_comando_serial(serial_buffer);
      serial_indice = 0;
    }
    else if(serial_indice < sizeof(serial_buffer) - 1)
    {
      serial_buffer[serial_indice++] = caractere_texto;
    }
    else
    {
      serial_indice = 0;
    }
  }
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
  if(flag_s)
  {
    Serial.begin(115200);
  }

  // inicia interrupção
  Timer1.initialize(t_s*1000000); // transforma t_s (s) para microssegundos (us)
  Timer1.attachInterrupt(Timer1_ISR);
}

void loop()
{
  receber_serial();

  if(flag_i)
  {
    flag_i = false;

    if(modo_hil && (!estado_hil_valido || millis() - hil_ultimo_estado_ms > 100))
    {
      parar();
    }
    else
    {
      medicao();
      if(theta_1 > -0.35 && theta_1 < 0.35) controle();
      else swing_up();
    }

    // PWM de retorno em cada amostra do controlador
    if(modo_hil)
    {
      Serial.print("U,");
      Serial.println((int)u);
    }

    // Diagnóstico legível a 10 Hz; o comando de controle já retorna a 500 Hz
    if(flag_s) cont_serial++;
    if(cont_serial >= 50)
    {
      cont_serial = 0;
      comunicacao();
    }
  }
}
