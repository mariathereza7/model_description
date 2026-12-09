# Diagnóstico da interrupção do SLAM — 08/12/2026

## Ensaio isolado e comparação posterior

Um ensaio sem interfaces gráficas reproduziu a falha com os parâmetros originais.
O relógio e a TF da odometria continuaram avançando, mas, em aproximadamente
250 s de tempo real do monitor, o mapa e `map → odom` estavam cerca de 13 s
de simulação atrasados. Ao redor de 270 s o atraso chegava a 30 s. A sonda
verificou 3.373 scans com TF `odom → lidar_link` disponível 0,5 s após o
recebimento; houve uma falha durante a inicialização. A falha ocorreu mesmo
sem RViz e sem `gzclient`.

Gravamos 297 s de sensores, TF e relógio. Uma cópia de reprodução remove apenas
as transformações `map → odom` da gravação para que cada instância de SLAM
publique sua própria transformação. Foram executadas duas reproduções em domínios
ROS isolados, com os mesmos dados, sem Gazebo: parâmetros originais (atualização
do mapa a cada 1 s) e alteração somente de `map_update_interval` para 3 s.
Ambas atravessaram o instante correspondente à falha ao vivo sem repetir o
atraso: perto de 300 s de monitor, o mapa estava cerca de 0,4 s e 0,6 s atrás,
respectivamente. Em cada execução foram medidas cerca de 3.600 TFs disponíveis.
Os testes não estabelecem que 3 s melhore ou resolva o problema. A reprodução
offline e a execução ao vivo têm carga e temporização diferentes.

O código da [versão Humble do slam_toolbox](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)
usa um bloqueio compartilhado ao gerar a grade e adicionar scans. Em um
[relato no repositório do projeto](https://github.com/SteveMacenski/slam_toolbox/issues/838),
o mantenedor descreve contenção desse bloqueio como possível causa de perda de
scans quando a grade é gerada frequentemente. É uma hipótese compatível com o
cenário, não uma confirmação da causa neste computador. O relatório inclui os
dados, parâmetros e gravação filtrada em `diagnosticos/slam_20261208/`.

Para reproduzir uma variante, use três terminais no mesmo domínio ROS isolado,
sem Gazebo nem outro publicador de `/clock` ou `/tf` nesse domínio:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=95
ros2 run slam_toolbox async_slam_toolbox_node --ros-args -r __node:=slam_toolbox --params-file "$PWD/diagnosticos/slam_20261208/parametros_1s.yaml"
```

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=95
/usr/bin/python3 diagnosticos/slam_20261208/monitor_slam.py /tmp/monitor_replay.txt 325
```

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source install/setup.bash
export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=95
ros2 bag play diagnosticos/slam_20261208/gravacao_filtrada --disable-keyboard-controls
```

Para comparar o intervalo de 3 s, substitua o arquivo de parâmetros pelo
`parametros_3s.yaml`. Os dois testes originais rodaram simultaneamente em
domínios separados. Ambos usam tempo simulado, inclusive o relógio gravado.

Na sessão em execução, o explorador parou por mapa ou TF antiga. Foram
observados aproximadamente 140 s de atraso de simulação em `/map` e
`map → odom`, enquanto `/clock`, `/lidar_plugin/out` e
`odom → base_link` permaneciam atualizados. O SLAM registrou sucessivos
descartes de scans por fila cheia e deixou de responder a consultas de
parâmetros e à solicitação de serialização do grafo.

Uma sonda independente verificou `odom → lidar_link` no timestamp de cada
scan, aguardando 0,5 s antes de consultar: 120 de 120 transformações estavam
disponíveis durante essa amostra, após a falha. Isso não prova como estava a
TF antes da falha nem identifica uma espera interna do processo do SLAM.

Durante a medição, o LiDAR publicou aproximadamente 10,84 scans por segundo
de tempo real e a simulação avançou cerca de 0,75 s por segundo real. A máquina
tem oito processadores lógicos; o `load average` estava perto de 23 e Gazebo,
interface do Gazebo e RViz consumiam vários núcleos. A memória disponível era
de aproximadamente 4,5 GiB e não havia uso de swap. São indícios de carga de
CPU, não prova de que ela causou a interrupção do SLAM.

A última grade publicada foi recuperada em `mapas/resgate_20261208_155059`.
É uma imagem desatualizada sem grafo serializado, portanto não permite retomar
o mapeamento anterior como grafo SLAM. A sessão foi preservada.

## Próximos ensaios necessários

1. Reproduzir a falha com registro contínuo de horários do scan, TF e mapa,
   carga de CPU, mensagens do SLAM e disponibilidade dos seus serviços.
2. Comparar uma execução com as interfaces gráficas e outra com a interface
   do Gazebo fechada, mantendo o restante da configuração e percurso tão
   semelhantes quanto possível; medir tempo até a falha e atualização do mapa.
3. Comparar parâmetros de carga do SLAM individualmente em novas sessões,
   preservando fechamento de ciclos, e validar um percurso prolongado antes
   de adotar qualquer alteração. Aumentar o timeout do explorador não corrige
   um mapa efetivamente desatualizado.
