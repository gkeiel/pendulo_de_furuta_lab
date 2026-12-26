# Pêndulo de Furuta Lab

Interface web para **simulação e controle de um pêndulo de Furuta**. A planta virtual é executada localmente no navegador e também pode ser integrada a um Arduino em modo *processor-in-the-loop* (*PIL*). No modo baseado em *hardware-in-the-loop* (*HIL*) a aplicação emula a dinâmica mecânica da planta, enquanto o microcontrolador executa o algoritmo de controle.

▶️ [ABRIR SIMULADOR](https://gkeiel.github.io/pendulo_de_furuta_lab/)

Os seguintes programas de controladores estão disponíveis:
- [PID](./pendulo_de_furuta_pid)

## Recursos

- Simulação dinâmica da planta com integração Runge–Kutta de quarta ordem.
- Animação do braço e do pêndulo, com visualização das medições e sinal de controle ao longo do tempo.
- Ajuste dos parâmetros físicos estimados da planta e do passo de simulação.
- Comunicação serial *HIL* com Arduino por Web Serial a 115200 baud.
- Exibição de diagnósticos do *firmware* e seleção do mapeamento do sinal do encoder.

## Executar

1. Sirva esta pasta em `localhost` ou por HTTPS.
2. Abra `index.html` no navegador.
3. Para usar o *HIL*, conecte um Arduino com o programa instalado e selecione **Conectar** na interface.

A simulação local não executa um controlador próprio, portanto para controle *HIL* o microcontrolador deve responder ao protocolo usado pela página.

## Notas

- A simulação usa um passo inicial de 0,1 ms. No *HIL*, o estado é enviado a cada 2 ms (500 Hz).
- Os valores de inércia do braço, atrito e ganho torque/PWM são estimativas editáveis.
- A geometria do modelo usa o braço girando em torno do eixo vertical e o pêndulo articulado na ponta. O zero angular do pêndulo corresponde à posição vertical para cima.
- Temporizadores do navegador não garantem execução em tempo real. O *firmware HIL* deve interromper a saída se deixar de receber atualizações da página.
- A interface foi desenvolvida com o auxílio de ferramentas de inteligência artificial, sendo posteriormente revisada e aprimorada pelo autor.