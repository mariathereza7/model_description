# Comparação de movimento — 02/12/2026

Ensaio em mundo livre com piso plano, Gazebo reiniciado entre os casos, robô
inserido na mesma pose nominal `(0, 0, 0)` e `sensor_noise:=true`. Foi enviado
`0,2 m/s` por 3,0 s de relógio simulado, com publicação aproximadamente a cada
0,1 s de tempo real. A leitura foi feita após comando zero e acomodação. A
odometria e a pose real foram comparadas pelos seus deslocamentos relativos nos
respectivos frames iniciais; os frames absolutos não foram subtraídos.

| Condição | Distância real | Distância odométrica | Diferença |
|---|---:|---:|---:|
| `motion_noise:=false` | 0,3446 m | 0,4666 m | +0,1220 m (+35,4% da distância real) |
| `motion_noise:=true` | 0,3415 m | 0,4649 m | +0,1233 m (+36,1% da distância real) |

As poses após acomodação foram aproximadamente `(0,02318, 0,00222, 0,01484)`
e `(0,02319, 0,00170, 0,01131)` em `(x, y, yaw)`; os comandos de entrada e
respectiva duração foram os mesmos. No caso com ruído, os comandos observados
variaram de 0,1240 a 0,2687 m/s e de -0,0698 a 0,0576 rad/s. Sem ruído, os
comandos observados foram 0,2 m/s e 0 rad/s.

Este par de execuções indica que o excesso de odometria persiste sem a
perturbação e foi semelhante nos dois casos. Não prova que o ruído nunca
contribua, nem identifica a causa do erro; confirmar com repetições e investigar
contato e deslizamento das rodas, geometria efetiva e controladores. Os dados
brutos resumidos estão em `sem_ruido.json` e `com_ruido.json`.

Para reproduzir, compile o pacote, execute duas simulações separadas, cada uma
iniciada com o mundo `mundo_livre.world` deste diretório, uma com
`motion_noise:=false` e outra com `motion_noise:=true`, e execute em cada caso:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
python3 ~/ros2_ws/scripts/medir_movimento.py NOME_DA_CONDICAO
```

Use o mesmo `ROS_DOMAIN_ID` do simulador e certifique-se de que nenhum outro nó
publique em `/cmd_vel`. O script comanda o robô fisicamente na simulação.
