# Simulação ROS 2 do robô diferencial

Este projeto contém a descrição URDF de um robô diferencial, a simulação no Gazebo Classic e nós ROS 2 para controle de pose, seguimento de missão e seguimento de trajetória em oito.

## Projeto final: visão geral e resultados

O projeto integra um robô diferencial em um galpão simulado para executar
operações de coleta, entrega e inspeção. O avaliador fornece as tarefas e as
estações; a árvore de comportamentos escolhe uma ordem válida e solicita as
rotas ao Nav2. Durante a prova, uma estação é bloqueada e novas tarefas são
adicionadas. A árvore consulta novamente a missão e submete um novo plano.

**Integrantes:** Victoria e Maria Tereza. As contribuições individuais ainda
precisam ser preenchidas pelas integrantes antes da entrega; não foram
atribuídas automaticamente.

Uma execução física no Gazebo concluiu as sete tarefas em **316,53 s**, com
**28,41/30 pontos**, conforme o evento `FINISHED/COMPLETED` registrado em
`diagnosticos/pontuacao_20261209/execucao_1/pontuacao_final.json`. Não houve
monitor de contatos nessa execução, portanto o resultado não comprova ausência
de colisões. Em uma repetição com a mesma configuração nominal, a navegação
para RACK_B atingiu o timeout após duas tarefas; o avaliador encerrou aos 600 s
com **21,28/30**. Os monitores dessa repetição não registraram contatos até o
encerramento da árvore. As condições não foram idênticas: o gerador de ruído
continuou em execução e o estado físico foi reinicializado separadamente.

A missão completa ainda precisa ser demonstrada de maneira reproduzível. O
mapa atual é parcial, houve contato com um carrinho em outro ensaio e não há
vídeo completo de uma execução bem-sucedida. Consulte
`diagnosticos/pontuacao_20261209/RESULTADOS.md` antes de interpretar os
resultados. A pontuação final deve ser obtida do evento `FINISHED`, pois o
serviço de consulta pode recalcular o tempo após o término.

### Papel das práticas no projeto final

| Prática ou componente | Papel efetivo na tarefa |
|---|---|
| Modelo do robô e controle diferencial | O URDF descreve a base e os sensores; o controlador diferencial executa os comandos de velocidade e publica a odometria. |
| Sensores e incertezas | O LiDAR publica `LaserScan` em `/lidar_plugin/out`; IMU e demais sensores estão configurados no robô. O nó de perturbação altera fisicamente os comandos de movimento. |
| Estimação | A odometria das rodas fornece `odom → base_link`. Na missão, o AMCL estima a pose em relação ao mapa e fornece `map → odom`; o EKF e o GPS das práticas não são a fonte de localização da missão. |
| SLAM | O `slam_toolbox` foi usado para construir o mapa salvo do galpão. Ele não é iniciado junto ao AMCL na execução descrita. O mapa permanece parcial e não há demonstração conclusiva de fechamento de ciclo. |
| Navegação | O Nav2 planeja no mapa e utiliza o LiDAR nos costmaps para perceber obstáculos. A TF esperada é `map → odom → base_link → lidar_link`. |
| Planejamento de tarefas | A árvore consulta o avaliador, enumera ordens que respeitam dependências e minimiza a distância euclidiana das estações; aguarda as confirmações de chegada e conclusão do avaliador. |
| Replanejamento | Ao receber a mudança, a árvore cancela a meta ativa, consulta a missão atualizada, submete o plano pendente e aguarda o reconhecimento antes de retomar. |

As seções históricas de práticas ao final deste README documentam experimentos
anteriores. Em caso de divergência, siga a sequência atual da seção **Ordem
para executar a missão logística completa** e o perfil em
`~/ros2_ws/PERFIL_EXECUCAO_FINAL.md`.

### Melhorias e como implementá-las

- **Cobertura e localização:** refazer ou complementar o mapa, visitar as áreas
  ainda desconhecidas, verificar ciclos e comparar scans com o mapa em cada
  estação. Recalibrar a conversão `world → map` se o mapa mudar.
- **Obstáculos móveis:** investigar o contato registrado com o carrinho e
  medir, em repetições, distâncias, tempo de reação e contatos com cenários de
  cruzamento e bloqueio. Ajustar sensores, costmaps e comportamento de parada
  com base nessas medições; os testes controlados anteriores não garantem
  segurança em todas as trajetórias.
- **Travamento e falha de navegação:** investigar o timeout em RACK_B e os
  avisos do planejador, mantendo evidências de TF, scans, comandos e planos.
  Depois, definir uma política de recuperação e replanejamento da tarefa que
  preserve a confirmação do avaliador.
- **Reprodutibilidade:** reiniciar todos os nós, registrar os parâmetros e as
  versões efetivamente carregadas e repetir provas desde a mesma pose e estado
  inicial. A semente fixa não garante trajetórias idênticas.
- **Evidências:** corrigir a interrupção antecipada do rosbag e gravar uma prova
  completa com a pontuação. A geração de replay deve usar dados de uma execução
  concluída; não há vídeo completo válido para a entrega no estado atual.

### Vídeo de apresentação da execução

Como não podemos comparecer na apresentação presencial, um vídeo com a execução
e instruções de como reproduzir e verificar os resultados pode ser encontrado [aqui, neste vídeo.](https://drive.google.com/file/d/1FHnAuVOTd2P5hdvKJitCxRA4jF8CXYu3/view?usp=sharing)
Há também uma pasta chamada Apresentação com o mapa utilizado pelo projeto.
Maria Tereza: responsável pela validação de sensores, mapeamento e localização 
Victoria: responsável pela parte de planejamento, árvore de missões e replanejamento dinâmico

Problemas encontrados como mapeamento parcial e ajustes do nó de exploração foram solucionados em conjunto. O mesmo vale para a documentação deste projeto.

## Ambiente e dependências do desafio

O ambiente utilizado é Ubuntu 22.04, ROS 2 Humble e Gazebo Classic 11.10.2.
O workspace inclui o robô `meu_robo_control`, o pacote
`warehouse_task_challenge` e o mundo `aws_robomaker_small_warehouse_world`.
As versões das fontes externas estão fixadas em `~/ros2_ws/dependencias.repos`:

| Repositório | Branch de origem | Commit |
|---|---|---|
| `warehouse_task_challenge` | `main` | `866d0e0f92c9d7fbb3badd765d699b24f1a9a9b2` |
| `aws-robomaker-small-warehouse-world` | `ros2` | `ee0af733315e78432408c3cd98d378ecee5f767c` |

A branch `ros2` do mundo é a indicada pelo README do desafio. Os repositórios
externos são clones independentes, ignorados pelo Git deste projeto. Para obtê-los
em um workspace novo, com `vcstool` instalado:

```bash
cd ~/ros2_ws
mkdir -p src
vcs import src < dependencias.repos
```

Além das dependências declaradas nos arquivos `package.xml`, a preparação usa
`rosdep`, `colcon` e `vcstool`. PlotJuggler é opcional para visualização.
Inicialize o `rosdep` se ainda não estiver configurado na máquina e atualize seu
índice. Em seguida, instale as dependências, incluindo explicitamente o pacote do
robô que fica aninhado:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
rosdep update
rosdep install --from-paths src \
  src/model_description/model_description/src/meu_robo_control \
  --ignore-src -r -y --rosdistro humble --skip-keys ament_python
```

**Exceção conhecida:** o `package.xml` do desafio declara a chave de build
`ament_python`, que não foi resolvida pelo índice `rosdep` neste ambiente. Por
isso o comando acima usa `--skip-keys ament_python`: todas as outras dependências
foram verificadas e o desafio compilou com as ferramentas ament e colcon do ROS
Humble já instaladas. Se a compilação falhar em uma instalação nova, verifique
essas ferramentas; ignorar a chave não as instala automaticamente.

## Compilação do desafio e do robô

Compile primeiro o desafio e seu mundo; em seguida compile o robô. A descoberta
padrão do `colcon` encontra o pacote externo `model_description` e não percorre
seu pacote interno `meu_robo_control`, portanto o segundo comando usa o caminho
específico. Não é necessário compilar `model_description` para usar o pacote
interno.

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws

colcon --log-base /tmp/ros2_ws_challenge_logs build \
  --base-paths src --packages-up-to warehouse_task_challenge --symlink-install

colcon --log-base /tmp/ros2_ws_robot_logs build \
  --base-paths src/model_description/model_description/src/meu_robo_control \
  --packages-select meu_robo_control --symlink-install

source install/setup.bash
ros2 pkg prefix aws_robomaker_small_warehouse_world
ros2 pkg prefix warehouse_task_challenge
ros2 pkg prefix meu_robo_control
ros2 pkg executables meu_robo_control
```

Carregue `/opt/ros/humble/setup.bash` e `~/ros2_ws/install/setup.bash` em cada
novo terminal. Esta compilação disponibiliza os três pacotes no mesmo workspace. A sequência
para iniciar a missão está na próxima seção; a execução física completa ainda
precisa ser validada.

## Arena do desafio

### Execução por scripts

Para abrir o RViz2 com renderização por software, em outro terminal:

```bash
cd ~/ros2_ws
./iniciar_rviz.sh
```

O script encerra instâncias anteriores de `rviz2` antes de iniciar uma nova.
Ele usa `ROS_LOCALHOST_ONLY=1` e tempo de simulação, e carrega
`rviz/mapeamento.rviz` com frame fixo `map`, mapa `/map` (Reliable e Transient
Local), LiDAR `/lidar_plugin/out`, modelo do robô, TF e o display `MarkerArray`
no tópico `/challenge04/visual_markers_map`. O script também inicia o nó
`marcadores_no_mapa`, que converte os marcadores originais do desafio de
`world` para `map` usando `config/transformacao_world_map.yaml`. Se o conversor
já estiver ativo, o script o reutiliza. Fechar o RViz encerra o conversor que
foi iniciado pelo próprio script.

O mapa aparece quando o servidor de mapa ou o SLAM o publica. A conversão dos
marcadores foi calibrada para `mapas/mapeamento_20261208_135821/mapa.yaml`;
um mapa diferente pode exigir uma nova calibração. Os rótulos e a indicação de
estação bloqueada são preservados. Para verificar o tópico convertido:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
ros2 topic info /challenge04/visual_markers_map
```

Se o RViz já estava aberto com a configuração antiga, altere o **Marker Topic**
do display `MarkerArray` para `/challenge04/visual_markers_map`, ou reinicie o
RViz com `./iniciar_rviz.sh`. Não selecione o tópico original
`/challenge04/visual_markers` com `Fixed Frame: map`: seus marcadores usam
`world` e esses frames não estão ligados por TF neste projeto.

### Ordem para executar a missão logística completa

Após compilar, execute os comandos abaixo em ordem. Mantenha abertos os
terminais da arena, do robô, da localização, do Nav2 e da missão enquanto forem
necessários. Todos devem usar o mesmo domínio ROS; os scripts carregam o
ambiente ROS e o workspace automaticamente.

**1. Terminal da arena:** inicie o Gazebo sem interface e aguarde a confirmação
de que os marcadores foram criados:

```bash
cd ~/ros2_ws
./iniciar_arena.sh --sem-interface
```

Para visualizar também a interface do Gazebo, use `./iniciar_arena.sh` no lugar
do comando acima. O RViz é independente da interface do Gazebo.

**2. Terminal do robô:** insira o robô em HOME e aguarde os dois controladores
serem ativados:

```bash
cd ~/ros2_ws
./inserir_robo.sh
```

Esse script inicia os sensores, a perturbação física e os controladores. Não
use `--teleop` durante a missão.

**3. Terminal da localização:** carregue o mapa padrão e inicie o AMCL:

```bash
cd ~/ros2_ws
./iniciar_localizacao.sh
```

Aguarde o mapa e o AMCL ficarem ativos. O mapa padrão é
`mapas/mapeamento_20261208_135821/mapa.yaml`, para o qual a conversão das
estações foi calibrada.

**4. Terminal do Nav2:** primeiro defina a pose inicial e, depois que o comando
retornar, inicie a navegação no mesmo terminal:

```bash
cd ~/ros2_ws
./definir_pose_inicial.sh --home
./iniciar_navegacao.sh
```

Use `--home` somente se o robô ainda estiver na posição inicial `(0, 0)` do
mundo. Se ele tiver sido movido, informe sua pose no mapa com
`./definir_pose_inicial.sh X_MAPA Y_MAPA YAW_RADIANOS`. Aguarde o Nav2 informar
que seus nós estão ativos.

**5. Terminal da missão:** inicie a árvore de planejamento e execução:

```bash
cd ~/ros2_ws
./executar_tarefa.sh
```

A árvore verifica os pré-requisitos, chama `/challenge04/start`, envia o plano
inicial e executa as tarefas. Ao receber a mudança dinâmica, cancela a meta
ativa, atualiza e submete o plano e, após o reconhecimento do avaliador, retoma
a missão. Não é necessário chamar `/challenge04/start` manualmente. A prova
usa o evento dinâmico padrão de 45 segundos.

**Visualização opcional:** em outro terminal, inicie o RViz para acompanhar o
mapa, o robô e o LiDAR:

```bash
cd ~/ros2_ws
./iniciar_rviz.sh
```

Acompanhe os eventos e o resultado no terminal da missão. Para encerrar,
pressione `Ctrl+C` primeiro na missão e confirme o cancelamento da meta; depois
encerre o Nav2, a localização, o robô e, por último, a arena. O RViz pode ser
fechado separadamente.

**Limitação dos ensaios:** o replanejamento foi validado com o avaliador e em
uma retomada curta no Gazebo, mas a missão física completa com obstáculos
móveis ainda não foi concluída. Em um ensaio anterior, o robô teve contato com
um carrinho; acompanhe a execução e interrompa-a se necessário. Detalhes em
`diagnosticos/replanejamento_dinamico/RESULTADOS.md` e
`diagnosticos/arvore_missao/RESULTADOS.md`.

Para testar somente a missão antiga de waypoints, use explicitamente:

```bash
./executar_tarefa.sh --waypoints
```

Ela não corresponde à prova logística, e o deslocamento no galpão ainda precisa
ser validado. Interrompa com `Ctrl+C` e não execute teleop, exploração ou outro
controlador simultaneamente. Os scripts não encerram processos antigos por conta
própria; o de inserção recusa criar outro robô quando encontra `meu_robo`.

### Comandos individuais equivalentes

Em cada terminal, prepare o mesmo ambiente:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
```

No primeiro terminal, configure os recursos e inicie apenas o servidor da arena:

```bash
export ROS_LOG_DIR=/tmp/ros_logs
export GAZEBO_LOG_PATH=/tmp/gazebo_logs
export GAZEBO_RESOURCE_PATH="$(ros2 pkg prefix aws_robomaker_small_warehouse_world)/share/aws_robomaker_small_warehouse_world:${GAZEBO_RESOURCE_PATH:-}"
mkdir -p "$ROS_LOG_DIR" "$GAZEBO_LOG_PATH"
ros2 launch warehouse_task_challenge arena.launch.py \
  robot_name:=meu_robo headless:=True start_rviz:=False
```

Após o servidor e os marcadores estarem prontos, em outro terminal com o mesmo
ambiente e caminho de recursos, inicie o cliente gráfico:

```bash
export GAZEBO_RESOURCE_PATH="$(ros2 pkg prefix aws_robomaker_small_warehouse_world)/share/aws_robomaker_small_warehouse_world:${GAZEBO_RESOURCE_PATH:-}"
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3
gzclient
```

Em outro terminal, insira o robô e confira os controladores:

```bash
ros2 launch meu_robo_control spawn_robot.launch.py \
  sensor_noise:=true motion_noise:=true caster_frictionless:=true teleop:=false
```

```bash
ros2 control list_controllers
ros2 topic echo /gazebo/model_states gazebo_msgs/msg/ModelStates --once
```

O comando individual equivalente à opção **legada** do terceiro script é:

```bash
ros2 launch meu_robo_control mission.launch.py
```

Para guardar parâmetros carregados durante um ensaio:

```bash
./scripts/registrar_ruido.sh registros_ruido/execucao_final
```

O destino do registro deve ser um diretório ainda inexistente. Os scripts
automatizam esses comandos, incluindo verificações de disponibilidade e
aguardando os marcadores antes de abrir o cliente.

Após compilar os pacotes, a arena pode ser iniciada a partir da raiz do
workspace com `./iniciar_arena.sh`. O script inicia o servidor e, quando ele
estiver disponível, abre `gzclient` em outro processo, com renderização por
software e o caminho de recursos do mundo AWS configurado. Encerrar a interface
ou pressionar `Ctrl+C` encerra os processos iniciados pelo script. Ele não
encerra servidores Gazebo já existentes.

O script aguarda a presença de todos os oito marcadores em `/gazebo/model_states`
antes de abrir a interface. Foram confirmados os modelos do galpão e os marcadores
`HOME`, `RACK_A`, `RACK_B`, `RACK_C`, `RACK_D`, `PACK_A`, `PACK_B` e `AUDIT`.
Uma captura da janela confirmou a renderização do galpão e de várias placas;
a acessibilidade de todas as estações ainda precisa ser verificada no cenário.

Com `base_link` na altura anteriormente medida de aproximadamente 0,034 m,
o plano do LiDAR fica aproximadamente 0,274 m acima do piso após a elevação
para 0,24 m em relação à base. Ele intercepta as
geometrias de colisão dos três obstáculos móveis, que se estendem em Z por
0,02–0,98 m, 0,02–1,04 m e 0,02–0,94 m. A detecção efetiva depende também do
campo de visão e alcance e deve ser testada pelo `LaserScan`.

Na arena em execução, foram recebidas mensagens `sensor_msgs/msg/LaserScan` em
`/lidar_plugin/out`: frame `lidar_link`, 720 amostras, faixa declarada de
0,12–12 m e ângulos de -1,5708 a +1,5708 rad (cerca de 180°). Em uma amostra
de aproximadamente 25 s, a taxa observada em tempo real foi 11,49 Hz; o URDF
configura 15 Hz no tempo de simulação. Também foram observados
`/imu_plugin/out` (~75,06 Hz), `/diff_drive_base_controller/odom` (~38,85 Hz)
e `/clock` (~7,83 Hz). Essas taxas variam com a carga e o ritmo da simulação;
os limites de alcance declarados não são uma medição de precisão do sensor.

As coordenadas originais de `config/stations.json` do desafio foram mantidas:
nenhuma alteração foi comprovada necessária até agora. Acessibilidade de cada
estação, footprint e alinhamento dos frames ainda precisam de validação. Se for
necessário ajustar uma aproximação, registre as coordenadas anteriores e novas e
a evidência, mantendo a tolerância e as demais regras do desafio.

Em teste exploratório de três comandos de avanço de 0,08 m/s por 1,5 s de
tempo real, a pose do Gazebo variou menos de 1 mm por tentativa, enquanto a
odometria indicou aproximadamente 4,7–4,8 cm. Em investigação posterior no
piso plano, o atrito da esfera de apoio fixa foi
uma forte contribuição para a diferença. A variante experimental ainda não foi
validada em curvas ou no galpão; consulte
[`RESULTADO.md`](../../registros_ruido/investigacao_contato_2026-12-02/RESULTADO.md).
O nó
`odom_noise_node` adiciona ruído apenas à estimativa; a perturbação física agora
é aplicada aos comandos por `motion_noise_node`, conforme descrito abaixo.
Com `slam.launch.py odom_noise:=false`, a transformação de `map` até
`lidar_link` esteve disponível na sessão de teste.

Para inserir e configurar o robô na arena já iniciada, em outro terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
ros2 launch meu_robo_control spawn_robot.launch.py \
  sensor_noise:=true motion_noise:=true caster_frictionless:=true
```

Esse launch publica a descrição, insere o modelo `meu_robo` e, após o spawn
bem-sucedido, ativa os dois controladores. Não inicia outro Gazebo. Para o fluxo
independente original, `full_robot.launch.py` continua iniciando o simulador e
inclui esse mesmo launch de inserção.

O `inserir_robo.sh` seleciona `caster_frictionless:=true`: o launch usa o URDF
atual com sensores ruidosos e LiDAR elevado e aplica `mu1=mu2=0` somente à
esfera fixa de apoio. As rodas motrizes mantêm seus próprios parâmetros de
atrito. O arquivo experimental antigo não é usado diretamente, pois contém uma
versão anterior dos sensores. A opção do launch é `false` por padrão quando ele
é executado diretamente; especifique `true` para reproduzir o script. Reinicie
o robô para carregar a alteração. A variante ainda precisa de validação em
curvas e no warehouse.

Para abrir também o teclado de teleop na arena existente, acrescente
`teleop:=true` ao comando `spawn_robot.launch.py` e use a janela `xterm` que
será aberta. Execute esse launch apenas uma vez: se o robô já foi inserido,
inicie somente o teleop em outro terminal com o mesmo ambiente ROS:

```bash
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args \
  -r /cmd_vel:=/cmd_vel
```

Não execute `full_robot.launch.py` enquanto a arena estiver aberta: ele tenta
iniciar outro `gzserver` no mesmo endereço. Nesse caso, a falha do servidor
encerra o launch e pode provocar mensagens `KeyboardInterrupt` e saída `-2` nos
outros processos. Verifique o primeiro erro no log e use o launch de inserção
para a arena existente.

## Recuperação do explorador

Ao detectar um obstáculo frontal a menos de `safe_distance` (0,65 m por
padrão, medidos pelo LiDAR), o explorador interrompe o avanço e inicia a
recuperação. Essa antecipação reduz a chance de encostar antes de tentar o giro,
mas ainda depende da velocidade, da latência e da geometria do ambiente.
Em recuperações por obstáculo frontal, o lado do giro é reavaliado pelo espaço
observado no LiDAR, evitando alternar cegamente entre os dois sentidos.
Durante o avanço, a correção de direção aponta para o lado com maior espaço
observado: um obstáculo à direita provoca um giro para a esquerda e vice-versa.

O `explorer_node` compara progresso da TF `map → base_link` com a mudança
mediana dos scans em uma janela configurável. Ele para, tenta giros alternados
e limita o número de recuperações; também para se mapa, TF ou LiDAR estiverem
desatualizados, se houver dados insuficientes ou se o espaço para girar for
pequeno. Se não houver espaço para girar, mas a frente e um dos lados estiverem
livres, ele tenta avançar em arco curto para o lado livre: 0,04 m/s por até
1 s, verificando o LiDAR continuamente. Se o espaço não for suficiente, o nó
entra em `HALTED`; não há recuo automático. Os giros e tentativas continuam
limitados. O LiDAR frontal não observa a traseira durante a manobra, portanto
o percurso deve ser acompanhado e a ausência de colisões não é garantida.
Os limites estão em `config/explorer_params.yaml`. A TF incorpora odometria e
correções do SLAM, e a comparação de scans é uma heurística, não uma medição
independente de pose; pode falhar ou parar em locais com poucas referências.
O nó não planeja rotas nem garante cobertura das estações.

Em um teste de integração no warehouse com o URDF padrão, o detector entrou em
recuperação e depois parou por espaço insuficiente para girar. Não foi
demonstrado que ele sai de todas as obstruções. Reinicie o nó após examinar a
região se entrar em `HALTED`.

Uma medição da odometria com a esfera sem atrito está em
`registros_ruido/odometria_caster_2026-12-04/RESULTADO.md`. Desde esta alteração,
o script de inserção aplica essa propriedade sobre o URDF atual; os arquivos
originais do URDF continuam sem a propriedade explícita.

## Mapeamento preliminar no warehouse

Com a arena e o robô iniciados, abra outro terminal e execute:

```bash
cd ~/ros2_ws
./iniciar_slam_explorer.sh
```

O script verifica LiDAR, odometria e ausência de outro publicador de velocidade;
inicia o SLAM, espera o primeiro mapa e inicia o explorador. `Ctrl+C` encerra
os dois processos: primeiro solicita o encerramento normal e, se necessário,
usa sinais de encerramento forçado após até 15 segundos. Salve o mapa e o grafo
antes de encerrar, pois a finalização forçada não preserva o estado em memória.
Ele não inicia o Gazebo nem insere o robô. A exploração faz
o robô se movimentar e deve ser acompanhada; não use teleop ao mesmo tempo.

Os comandos individuais equivalentes, em terminais separados com o mesmo
ambiente ROS (`ROS_LOCALHOST_ONLY=1`), são:

```bash
ros2 launch meu_robo_control slam.launch.py odom_noise:=false
```

```bash
ros2 launch meu_robo_control explorer.launch.py
```

O SLAM usa `/lidar_plugin/out`, frames `map`, `odom`, `base_link` e LiDAR
`lidar_link`, faixa 0,12–12 m e tempo de simulação. O explorador é reativo e
não garante cobertura nem visita às estações. Em ensaio em 02/12/2026,
LiDAR, odometria e mapa publicaram continuamente, mas os trechos observados
não demonstraram percurso pelas estações ou fechamento de ciclo. A divergência
da odometria também limita a confiabilidade do mapa.

Se o RViz mostrar falhas de TF para os frames do robô, verifique os tempos:

```bash
ros2 run tf2_ros tf2_echo map base_link
ros2 topic echo /clock --once
```

Se `map → odom` ficar muito atrasado em relação ao relógio e à odometria,
o SLAM pode ter deixado de processar scans. Os logs podem mostrar filas cheias.
Salve o mapa antes de reiniciar SLAM e exploração: `map_saver_cli` guarda a
imagem e os metadados, mas não o grafo interno necessário para continuar o
mesmo mapeamento. A configuração usa `throttle_scans: 3` para reduzir carga;
isso não garante ausência de travamentos e deve ser validado em percursos longos.
O avaliador publica os frames `world` e `challenge04_world` separadamente: eles
podem aparecer com aviso no display TF quando o frame fixo é `map`, mesmo se os
frames do robô estiverem corretos. Não suponha uma transformação identidade
entre `world` e `map`; ela precisa ser determinada antes de usar as estações.

A captura parcial `mapas/warehouse_parcial_2026-12-02.yaml` foi salva antes
da atualização do alcance mínimo do SLAM e não está validada para navegação.
Para salvar uma nova captura com o SLAM em execução:

```bash
cd ~/ros2_ws
./salvar_mapa.sh mapas/warehouse_novo
```

O diretório escolhido não pode existir previamente. O script salva a grade
`mapa.pgm`, seus metadados `mapa.yaml`, os parâmetros ativos do SLAM e o grafo
serializado (`grafo.posegraph` e `grafo.data`). Com o robô em movimento, a
grade e o grafo são salvos sequencialmente e podem representar instantes
diferentes; pare a exploração para um snapshot consistente. A geração dos
arquivos não garante que a cobertura ou a qualidade do mapa estejam adequadas.

Os comandos individuais de salvamento são:

```bash
ros2 param dump /slam_toolbox > ~/ros2_ws/mapas/slam_parametros_ativos.yaml
ros2 run nav2_map_server map_saver_cli -f ~/ros2_ws/mapas/warehouse_novo
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph \
  "{filename: '$HOME/ros2_ws/mapas/warehouse_grafo'}"
```

## Localização com mapa provisório

O script `iniciar_localizacao.sh` inicia o `map_server`, o AMCL e o gerenciador
de ciclo de vida. Ele usa por padrão o mapa parcial
`mapas/mapeamento_20261208_135821/mapa.yaml`. Para outro mapa, informe o
caminho do YAML como argumento. O AMCL usa `/lidar_plugin/out`, os frames
`map`, `odom` e `base_link`, e `use_sim_time: true`. Os parâmetros de ruído do
AMCL são valores iniciais e ainda precisam ser ajustados e validados.

As dependências são `ros-humble-nav2-amcl`, `ros-humble-nav2-map-server` e
`ros-humble-nav2-lifecycle-manager`. Com acesso de administrador, instale-as:

```bash
sudo apt update
sudo apt install ros-humble-nav2-amcl ros-humble-nav2-map-server ros-humble-nav2-lifecycle-manager
```

As versões instaladas no ensaio foram AMCL
`1.1.20-1jammy.20261110.104605` e lifecycle manager
`1.1.20-1jammy.20261110.112658`; `map_server` instalado:
`1.1.20-1jammy.20261110.104635`.

Com a arena e o robô ativos, e sem SLAM ou outro localizador no mesmo domínio,
abra outro terminal:

```bash
cd ~/ros2_ws
./iniciar_localizacao.sh
```

O AMCL aguarda uma pose inicial no frame `map`. Para o robô inserido em
`HOME=(0,0)` com orientação zero em `world`, execute:

```bash
cd ~/ros2_ws
./definir_pose_inicial.sh --home
```

Em outras poses, informe `x`, `y` e `yaw` em radianos no frame `map`:

```bash
./definir_pose_inicial.sh X_MAPA Y_MAPA YAW_RADIANOS
```

A relação medida para o mapa selecionado é `map ← world`: translação
`(1,7705, 2,4584) m` e rotação `-0,1585 rad`. O ajuste foi obtido pelo
alinhamento de scans com o mapa em seis posições e conferido em sete posições;
é válido para este mapa e mundo, e não é a origem indicada no YAML da imagem.
O arquivo `config/transformacao_world_map.yaml` registra os valores; a
conversão não publica uma TF adicional. Para converter as posições das estações:

```bash
cd ~/ros2_ws
./converter_estacoes.sh
```

A célula da meta de RACK_D está livre na grade ROS, mas há regiões
desconhecidas nas proximidades. As posições convertidas, por si só, não
garantem que todas as estações sejam navegáveis.

Use `./definir_pose_inicial.sh --home` somente enquanto o robô estiver em HOME,
com orientação zero no mundo. Se o AMCL se perder em outro ponto, informar HOME
novamente fará a pose estimada divergir; pare o robô e forneça sua pose atual
no mapa com **2D Pose Estimate** no RViz ou com o script. Em uma sessão posterior
ao ensaio de 14 m, foi observada perda de localização de aproximadamente 7,5 m;
a robustez em trajetos adicionais e a recuperação autônoma ainda não foram
demonstradas.

Em dois percursos guiados pela pose real do simulador exclusivamente para
teste, o AMCL acompanhou 6,13 m e 14,0 m, incluindo curvas. O segundo percorreu
RACK_A, AUDIT, PACK_A e HOME; em 86 amostras, a diferença de posição entre
AMCL e a referência convertida teve média de 0,072 m e máximo de 0,163 m.
Esses ensaios não validam a navegação autônoma nem o galpão inteiro. RACK_A
apresentou discrepâncias de scan e há áreas desconhecidas próximas de RACK_D. As medições estão em
`diagnosticos/localizacao_20261208/`.

## Planejamento, árvore da missão e replanejamento dinâmico

Depois de iniciar a arena, o robô, a localização, definir a pose inicial e
iniciar o Nav2, execute em outro terminal:

```bash
cd ~/ros2_ws
./executar_tarefa.sh
```

A árvore aguarda mapa, LiDAR e TF recentes, serviços do avaliador, estados
ativos de mapa, AMCL e Nav2, e a proteção de comandos habilitada por
`iniciar_navegacao.sh`. Ela consulta a missão, calcula a menor distância
Euclidiana entre estações respeitando precedências e inicia a prova. A pose de
partida vem da localização em `map`, convertida para `world`; erros de
localização podem alterar a eficiência calculada pelo avaliador. A conversão
usa `config/transformacao_world_map.yaml`, calibrada para o mapa padrão. Não
use outro mapa sem recalibrar essa transformação.

Cada tarefa depende de `PLAN_ACCEPTED`, confirmação de navegação, sucesso do
Nav2, `ARRIVED` e `TASK_COMPLETED` conforme aplicável. A árvore acompanha a
missão com QoS `transient_local` e os eventos do avaliador. Ao receber a
mudança dinâmica, cancela a meta ativa, aguarda seu término, consulta novamente
a missão e calcula a melhor ordem das tarefas pendentes. Se uma conclusão já
foi solicitada, aguarda a confirmação ou rejeição antes de consultar a missão. Só após o avaliador
aceitar o plano envia `replan_ack` e retoma. Tarefas concluídas são preservadas
e destinos bloqueados não são escolhidos. Se a mudança chegar enquanto a meta
aguarda aceite, a árvore espera esse aceite para cancelá-la antes de prosseguir. Se o cancelamento for recusado, a árvore falha
e não prossegue; confirme a parada do Nav2, pois a recusa pode deixar a meta ativa.

Com `Ctrl+C` ou falha, a árvore solicita cancelamento da meta. Confira se o Nav2
aceitou o cancelamento. Se o aceite de uma meta atrasar após o timeout, o
processo permanece aguardando a resposta para cancelá-la; se a resposta não
chegar, confira o Nav2 antes de forçar a saída. Eventos e comandos são
assíncronos: um comando já em trânsito antes de a mudança ser conhecida não
pode ser revogado. A missão física completa com obstáculos ainda precisa ser
validada; houve contato no ensaio anterior descrito abaixo.

Para recompilar após alterações:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --base-paths src/model_description/model_description/src/meu_robo_control --packages-select meu_robo_control --symlink-install
source ~/ros2_ws/install/setup.bash
```

Para repetir os testes de falha em um domínio ROS isolado, sem a arena real:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=86 ROS_LOCALHOST_ONLY=1
for caso in meta_rejeitada abortada timeout cancelamento json_evento json_missao aceite_tardio sem_arrival sem_confirmacao; do
  CASO_ARVORE="$caso" python3 diagnosticos/arvore_missao/teste_falhas.py --ros-args \
    -p robot_name:=meu_robo \
    -p stations_file:="$PWD/src/warehouse_task_challenge/config/stations.json" \
    -p mission_file:="$PWD/src/warehouse_task_challenge/config/mission.json" \
    -p use_sim_time:=true
done
```

Os casos usam um avaliador e um servidor de ação de teste; não execute outros
nós no domínio 86 durante esses ensaios. Os logs registrados anteriormente
estão em `diagnosticos/arvore_missao/falha_*.log`.

O teste com avaliador real e Nav2 simulado completou as cinco tarefas iniciais;
um ensaio posterior no Gazebo confirmou cancelamento da meta, aceitação do
plano dinâmico, reconhecimento do `replan_ack` e retomada da navegação.
Em outra tentativa física, com a mudança adiada para testar a missão inicial,
o robô concluiu três tarefas antes de tocar no carrinho móvel 1. O monitor
interrompeu a execução; a missão inicial física ainda não foi concluída.
Evidências e limites: `diagnosticos/arvore_missao/RESULTADOS.md`.

Para repetir os cenários de replanejamento com avaliador real e Nav2 simulado,
use um domínio ROS isolado, sem outros nós:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export ROS_DOMAIN_ID=84 ROS_LOCALHOST_ONLY=1
for caso in antes_entrega apos_entrega pack_ativa aceite_tardio durante_conclusao apos_iniciais cancelamento_negado; do
  CASO_REPLANEJAMENTO="$caso" python3 diagnosticos/replanejamento_dinamico/teste_replanejamento.py --ros-args \
    -p robot_name:=meu_robo \
    -p stations_file:="$PWD/src/warehouse_task_challenge/config/stations.json" \
    -p mission_file:="$PWD/src/warehouse_task_challenge/config/mission.json" \
    -p use_sim_time:=true
done
```

Os resultados e as limitações dos testes estão em
`diagnosticos/replanejamento_dinamico/RESULTADOS.md`.

## Registrar um ensaio da missão

Com arena, robô, localização, pose inicial e Nav2 já ativos, é possível iniciar
a missão enquanto se registram parâmetros, log e tópicos ROS:

```bash
cd ~/ros2_ws
./registrar_ensaio.sh diagnosticos/meu_ensaio
```

Escolha um diretório que ainda não exista. O script não monitora contatos nem
substitui o acompanhamento do robô. Ao final, confira `missao.log`,
`rosbag.log`, `estado_rosbag.txt` e a pasta `ruido`. O rosbag pode terminar
antes da missão; confira seu conteúdo e duração com:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 bag info diagnosticos/meu_ensaio/rosbag
```

Se um rosbag contiver a prova completa e `FINISHED/COMPLETED`, pode-se gerar um
vídeo acelerado reconstruído a partir das poses e da pontuação registradas:

```bash
cd ~/ros2_ws
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
python3 diagnosticos/pontuacao_20261209/gerar_video_rosbag.py \
  diagnosticos/meu_ensaio/rosbag diagnosticos/meu_ensaio/replay.mp4
```

Esse vídeo é uma reconstrução dos dados, não uma gravação da tela do RViz. O
gerador recusa apresentar um rosbag incompleto como execução bem-sucedida.

A pontuação definitiva é a do evento `FINISHED` no log da missão. Neste
avaliador, chamar `/challenge04/get_score` depois do término pode recalcular o
tempo decorrido e retornar valor diferente. O reset do avaliador não move o
robô para HOME. Os ensaios registrados em `diagnosticos/pontuacao_20261209`
incluem uma conclusão com 28,41 pontos e uma repetição com timeout e 21,28
pontos ao limite da prova; o rosbag da repetição não cobre seu término.

## Navegação com Nav2

Os pacotes `ros-humble-navigation2` e `ros-humble-nav2-bringup` são
necessários. A navegação é iniciada depois da arena, do robô e da localização
com pose inicial. Não execute teleop, explorador ou outro controlador ao mesmo
tempo. O script verifica essa condição na inicialização.

```bash
cd ~/ros2_ws
./iniciar_navegacao.sh
```

Para enviar uma meta em `map`, informe posição em metros e orientação em
radianos. Acompanhe o robô durante o teste; `Ctrl+C` solicita cancelamento.

```bash
cd ~/ros2_ws
./enviar_meta.sh X_MAPA Y_MAPA YAW_RADIANOS
```

`enviar_meta.sh` verifica se a TF recente confirma a chegada após uma resposta
de sucesso do Nav2. Isso não protege outros clientes que chamem a ação
diretamente e não substitui a validação da localização. O nó de suavização é
o único publicador Nav2 em `/cmd_vel`; o nó de perturbação encaminha o comando
ao controlador. As árvores de navegação usam giro, espera e limpeza de
costmaps, sem a recuperação de ré.

Durante o uso de `iniciar_navegacao.sh`, o parâmetro
`nav2_exclusive_guard` do nó `motion_noise_node` fica ativo. Se a descoberta
ROS identificar qualquer publicador adicional em `/cmd_vel`, ou se o
`velocity_smoother` deixar de ser o único publicador, o nó encaminha velocidade
zero ao controlador. A descoberta não é instantânea e não impede que outro
processo publique no tópico. O script restaura o valor anterior ao encerrar;
se for terminado abruptamente, a proteção pode permanecer ativa. Use o script
para obter essa proteção: iniciar o launch diretamente não a habilita.

Nos ensaios posteriores, as oito metas foram alcançadas com ruído e obstáculos
estacionados; o maior erro real foi 0,176 m. Os três tipos de obstáculos
cruzaram o trajeto em testes controlados sem contatos registrados. Um teste de
bloqueio de corredor também terminou sem contato, mas não demonstrou que o robô
espera parado até a liberação. Uma meta fora do mapa foi abortada após
recuperação, com comando final zero. Falta validar a missão completa com o
gerenciador de obstáculos e demonstrar espera segura em bloqueio persistente.
Os dados e limites estão em
`diagnosticos/nav2_20261208/verificacao_estacoes/RESULTADOS.md`.

**Histórico dos primeiros ensaios:** com `tf2`/`tf2_ros` 0.25.23, uma meta foi marcada
como concluída sem o robô chegar; o log registrou TF antiga, e os servidores
de controle e planejamento travaram ao encerrar. Um
[defeito no tf2 dessa versão](https://github.com/ros2/geometry2/issues/992)
pode causar esse bloqueio. O script de navegação recusa iniciar com os pacotes
`tf2` ou `tf2_ros` anteriores a 0.25.24. Após atualizar para 0.25.24 e
reiniciar os nós, uma meta curta foi alcançada com distância real posterior
de 0,086 m; o cancelamento foi confirmado, e os três modelos de obstáculos
foram marcados e removidos dos costmaps em testes com o robô parado.
Num teste com um carrinho em movimento, a meta foi cancelada após 30 s sem
conclusão; não foi feita medição de contatos e ainda não foi demonstrada
passagem segura naquele teste. Os ensaios posteriores estão descritos acima;
a missão completa continua pendente. Evidências históricas em
`diagnosticos/nav2_20261208/tf02524/RESULTADOS.md`.

Em um teste posterior, o Gazebo registrou contato da roda direita com o segundo
carrinho móvel. O footprint foi ampliado para `0,54 × 0,49 m`, a inflação para
`0,55 m` e a velocidade linear máxima de comando reduzida para `0,12 m/s`.
A meta curta voltou a ser alcançada, mas os três ensaios com obstáculos móveis
terminaram por cancelamento preventivo ou timeout. A captura de contatos na
repetição não recebeu mensagens; aquele teste não comprovou passagem segura.
A perturbação física pode alterar a velocidade efetiva.

```bash
sudo apt update
sudo apt install --only-upgrade 'ros-humble-tf2*'
```

## Dificuldades encontradas

### Mapa e TF desatualizados durante o SLAM

Em alguns percursos, o explorador parou com o aviso `Mapa ou TF ausente ou
antiga`. O LiDAR e a TF `odom → base_link` continuavam atualizados, mas o mapa
e `map → odom` eram publicados com timestamps antigos. O explorador para porque
não consegue verificar com confiança sua posição no mapa. O SLAM também
registrou descarte de scans por fila cheia.

Uma hipótese é a contenção de um **mutex**, um mecanismo que permite que apenas
uma operação por vez altere ou leia uma estrutura compartilhada. No
`slam_toolbox`, a geração da grade de ocupação e a inclusão de scans no grafo
utilizam um bloqueio compartilhado. Enquanto uma operação o mantém, a outra
precisa esperar. Conforme o grafo e o mapa crescem, a geração da grade pode
levar mais tempo; se novos scans chegarem durante essa espera, eles podem se
acumular e ser descartados quando a fila ficar cheia. Isso pode atrasar o
processamento das medições e, consequentemente, a atualização da localização.

O mecanismo é descrito no [código do SLAM Toolbox para Humble](https://github.com/SteveMacenski/slam_toolbox/blob/humble/src/slam_toolbox_common.cpp)
e em um [relato discutido pelo mantenedor](https://github.com/SteveMacenski/slam_toolbox/issues/838).
Ele é uma hipótese compatível com os sintomas, **não uma causa confirmada**
para esta falha: existem outras possíveis causas para a fila cheia e para o
atraso, incluindo a temporização e a carga da simulação.

Em um ensaio sem as interfaces gráficas, a falha foi reproduzida após cerca de
quatro minutos. Depois, a mesma gravação foi reproduzida sem Gazebo, comparando
atualizações do mapa a cada 1 s e 3 s; ambas passaram pelo instante da falha
sem travar. Isso não demonstra que mudar o intervalo resolva o problema. O
procedimento, as medições e os parâmetros estão documentados em
`~/ros2_ws/DIAGNOSTICO_SLAM_2026-12-08.md`. Não aumente apenas a tolerância do
explorador para mascarar o atraso: isso permitiria movimento com uma
localização antiga.

## Ensaio com LiDAR elevado

O LiDAR foi movido de Z=0,19 m para Z=0,24 m em relação à base: em piso livre,
a montagem anterior detectava retornos laterais a aproximadamente 0,125 m,
compatíveis com as rodas, e eles desapareceram com a nova altura. O LiDAR ainda
intercepta em altura os obstáculos móveis. O novo teste com o explorador
realizou um giro de recuperação, mas parou por espaço insuficiente e não
demonstrou visita às estações nem fechamento de ciclo. O mapa e o grafo
parciais estão em `mapas/ensaio_explorer_atualizado_2026-12-04/lidar_ajustado/`.
A geometria e a confiabilidade da odometria no galpão continuam pendentes.

## Perturbação de movimento e odometria

O bringup inicia `motion_noise_node` por padrão. Publique comandos em `/cmd_vel`:
o nó altera as velocidades linear e angular e as envia ao controlador físico em
`/diff_drive_base_controller/cmd_vel_unstamped`. O ruído é aplicado aos comandos
de atuação, não diretamente à pose nem à estimativa; seu efeito efetivo depende
da dinâmica e dos contatos do robô. Os parâmetros estão em
`config/motion_noise.yaml`: desvios relativos linear e angular de 0,20, desvio
angular proporcional à velocidade linear de 0,20, semente 7 e timeout de 0,35 s.
Comando zero permanece zero e a perda de comandos provoca uma parada. Não
publique diretamente no tópico do controlador, pois isso contorna a perturbação.
Para referência sem perturbação, use `motion_noise:=false` no launch do robô.

O controlador diferencial é a única fonte de `/diff_drive_base_controller/odom`
e da TF `odom → base_link`; o SLAM publica `map → odom` e o
`robot_state_publisher` publica `base_link → lidar_link`. Não ative outra fonte
da mesma TF. `slam.launch.py odom_noise:=true` foi desativado: o antigo
`/odom_noisy` não era acompanhado por uma TF equivalente, portanto não era
coerente para o SLAM. Os experimentos antigos com essa opção neste README e em
`ROTEIRO_DEMONSTRACAO.md` precisam ser refeitos com o novo modelo.

O perfil de ruído previsto para a entrega e os hashes dos arquivos estão em
[`PERFIL_EXECUCAO_FINAL.md`](../../PERFIL_EXECUCAO_FINAL.md). Confirme esses
valores na execução efetiva. Os nós próprios de navegação usam `use_sim_time`;
o watchdog de comandos usa relógio monotônico para funcionar também com o
Gazebo pausado. Mantenha apenas uma instância do robô, controlador e
localizador para evitar publicadores de TF conflitantes.

Em um mundo vazio isolado, um comando de 0,2 m/s produziu comandos perturbados
entre 0,124 e 0,244 m/s e velocidade angular entre -0,063 e 0,097 rad/s; o
robô se deslocou cerca de 0,52 m e a odometria indicou cerca de 0,72 m. Sem
perturbação, a saída permaneceu 0,2 m/s e 0 rad/s. O watchdog foi verificado
com parada após interrupção dos comandos. Esse ensaio não prova desempenho no
galpão: a forte diferença de odometria e a possível obstrução na arena ainda
precisam ser investigadas, assim como o ajuste e a repetibilidade da missão.

## Inicialização do Gazebo

Em um terminal, inicie o mundo padrão, o robô `meu_robo` e os controllers:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch meu_robo_control full_robot.launch.py
```

Por padrão, o robô é iniciado com ruído nos sensores. Para iniciar sem ruído:

```bash
ros2 launch meu_robo_control full_robot.launch.py sensor_noise:=false
```

O launch inicia o Gazebo, publica o URDF, cria o robô e ativa:

- `joint_state_broadcaster`
- `diff_drive_base_controller`

O teleop fica desativado por padrão. Para iniciar o teclado, use:

```bash
ros2 launch meu_robo_control full_robot.launch.py teleop:=true
```

Não execute teleop junto com os nós de missão ou trajetória, pois todos publicam comandos de velocidade.

Verifique os controladores:

```bash
ros2 control list_controllers
```

Resultado esperado:

```text
diff_drive_base_controller active
joint_state_broadcaster active
```

Verifique a odometria:

```bash
ros2 topic echo /diff_drive_base_controller/odom --once
```

Após essa etapa, execute somente um controlador de movimento por vez. Por
exemplo, para a trajetória em oito:

```bash
ros2 launch meu_robo_control trajectory.launch.py
```

Para a trajetória com fusão opcional de sensores:

```bash
ros2 launch meu_robo_control trajectory_estimated.launch.py \
  use_sensor_fusion:=true
```

Sem influência dos sensores, usando a odometria direta:

```bash
ros2 launch meu_robo_control trajectory_estimated.launch.py \
  use_sensor_fusion:=false
```

### Alternativa para WSL ou problemas gráficos

Se a janela do Gazebo ficar preta, vazia, o `gzclient` fechar ou houver mais de
uma instância antiga do servidor, use primeiro este ambiente:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

export ROS_LOCALHOST_ONLY=1
export GAZEBO_IP=127.0.0.1
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3
export ROS_LOG_DIR=/tmp/ros_logs
export GAZEBO_LOG_PATH=/tmp/gazebo_logs

mkdir -p "$ROS_LOG_DIR" "$GAZEBO_LOG_PATH" "$HOME/.gazebo"

pkill -x gzclient 2>/dev/null || true
pkill -x gzserver 2>/dev/null || true
pkill -x spawner 2>/dev/null || true
```

Inicie somente o servidor Gazebo e o robô, sem a interface gráfica:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meu_robo_control full_robot.launch.py \
  world:=$(ros2 pkg prefix meu_robo_control)/share/meu_robo_control/worlds/slam_large.world \
  gui:=false \
  sensor_noise:=false
```

O terminal deve informar que o robô foi criado e que os dois controllers foram
ativados. Em outro terminal, abra apenas o cliente gráfico com renderização por
software:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export GAZEBO_MASTER_URI=http://127.0.0.1:11345
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3

gzclient --verbose
```

O `gzclient` deve ser iniciado em um segundo terminal, mantendo o mesmo
`GAZEBO_MASTER_URI` do `gzserver`. Se a renderização continuar indisponível,
use somente o primeiro terminal com `gui:=false`; o Gazebo, os controllers, os
sensores e o SLAM continuarão funcionando sem a interface gráfica.

Se quiser testar com ruído, troque `sensor_noise:=false` por:

```bash
sensor_noise:=true
```

Para testar apenas o servidor e ignorar completamente o OpenGL, mantenha o
`gui:=false` e verifique em outro terminal:

```bash
ros2 service list | grep spawn
ros2 control list_controllers
ros2 topic info /diff_drive_base_controller/odom -v
```

Confirme que há somente um servidor ativo:

```bash
pgrep -af 'gzserver|gzclient'
```

Se o comando retornar mais de um processo, encerre as instâncias antigas e repita o procedimento. Essa alternativa separa problemas do servidor Gazebo de problemas de renderização do `gzclient` no WSLg.

## Exercício 1.1 — Controle de pose contínuo

O nó é `pose_control_node`. Ele recebe uma meta em `/goal_pose`, lê a odometria e publica `Twist` em `/cmd_vel`. O launch remapeia esses tópicos para o controlador do Gazebo.

Com o Gazebo rodando, execute:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch meu_robo_control mission.launch.py
```

Esse launch inicia o controlador de pose e o `mission_node`. Para testar apenas o controlador, execute:

```bash
ros2 run meu_robo_control pose_control_node --ros-args \
  -p use_sim_time:=true \
  -r /odom:=/diff_drive_base_controller/odom \
  -r /cmd_vel:=/cmd_vel
```

Em outro terminal, publique uma meta:

```bash
ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: odom}, pose: {position: {x: 1.0, y: 0.0, z: 0.0}, orientation: {w: 1.0}}}"
```

Observe os comandos gerados:

```bash
ros2 topic echo /diff_drive_base_controller/cmd_vel_unstamped
```

Os ganhos PID e limites do controlador estão em:

```text
src/model_description/model_description/src/meu_robo_control/config/controller_params.yaml
```

O controlador usa a classe `PID` do módulo reutilizável `meu_robo_control/pid_controller.py`. Ela implementa termos proporcional, integral e derivativo, limites de saída e anti-windup. Os valores `kp_*`, `ki_*` e `kd_*` são carregados do YAML pelo `pose_control_node`.

## Exercício 1.1 — Bônus: três manobras

O nó `maneuver_pose_node` executa cada meta como uma máquina de estados:

1. gira até apontar para o waypoint;
2. avança até a posição;
3. gira até a orientação final.

Compile os pacotes, se necessário:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws

colcon build \
  --base-paths src/model_description/model_description/src/meu_robo_control \
  --packages-select meu_robo_control \
  --symlink-install

colcon build \
  --base-paths src/model_description/model_description/src/meu_robo_control \
  --packages-select meu_robo_control \
  --symlink-install

source install/setup.bash
```

Em um primeiro terminal, inicie o Gazebo e os controladores:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch meu_robo_control full_robot.launch.py
```

Confirme que os controladores estão ativos:

```bash
ros2 control list_controllers
```

O resultado esperado contém:

```text
diff_drive_base_controller active
joint_state_broadcaster active
```

Em um segundo terminal, execute a missão com o controlador de três manobras:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch meu_robo_control maneuver_mission.launch.py
```

Os waypoints são carregados de `config/waypoints.yaml`. Para acompanhar os comandos enviados:

```bash
ros2 topic echo /diff_drive_base_controller/cmd_vel_unstamped
```

O terminal do `maneuver_pose_node` informa as transições entre `rotate_initial`, `translate` e `rotate_final`. Não execute `mission.launch.py`, teleop ou `trajectory.launch.py` ao mesmo tempo, pois todos podem publicar comandos no mesmo controlador.

Os parâmetros estão em `config/maneuver_params.yaml`. O nó publica no mesmo controlador diferencial, portanto não deve ser executado junto com `mission.launch.py` ou com `trajectory.launch.py`.

## Exercício 1.2 — Seguimento de missão

Os waypoints estão em:

```text
src/model_description/model_description/src/meu_robo_control/config/waypoints.yaml
```

O arquivo atual contém quatro pontos:

```text
(0, 0, 0)
(2, 0, 1.57)
(2, 2, 3.14)
(0, 2, 0)
```

Execute:

```bash
ros2 launch meu_robo_control mission.launch.py
```

O `mission_node` publica cada ponto em `/goal_pose` e só avança quando o robô entra no raio `acc_rad`:

```bash
ros2 topic echo /goal_pose
```

Para acompanhar a posição real:

```bash
ros2 topic echo /diff_drive_base_controller/odom
```

O valor `acc_rad` é uma tolerância em metros. Um valor típico é `0.15`; ele não controla a velocidade.

### (Bônus) Compare o seguimento de uma missão usando o controle de pose com três manobras e o contínuo

Execute a mesma missão duas vezes, sempre iniciando o robô na mesma pose e usando o mesmo `waypoints.yaml`.

| Critério | Controle contínuo | Três manobras |
|---|---|---|
| Suavidade | Maior | Menor |
| Paradas entre pontos | Poucas ou nenhuma | Rotação e translação separadas |
| Facilidade de implementação | Média | Alta |
| Precisão da orientação final | Depende dos ganhos PID | Controlada explicitamente |
| Adequação para trajetória em oito | Melhor | Inadequada |
| Adequação para waypoints discretos | Boa | Boa |
| Velocidade do percurso | Geralmente maior | Geralmente menor |
| Sensibilidade aos ganhos | Maior | Menor |

Controle contínuo:

```bash
ros2 launch meu_robo_control mission.launch.py
```

Controle com três manobras:

```bash
ros2 launch meu_robo_control maneuver_mission.launch.py
```

Não execute os dois ao mesmo tempo. Compare no PlotJuggler:

```text
/diff_drive_base_controller/odom/pose/pose/position/x
/diff_drive_base_controller/odom/pose/pose/position/y
/diff_drive_base_controller/odom/twist/twist/linear/x
/diff_drive_base_controller/odom/twist/twist/angular/z
```

Os principais critérios experimentais são o tempo total da missão, o erro de posição e orientação em cada waypoint, a velocidade máxima, a distância percorrida, a quantidade de paradas e a suavidade dos comandos.

## Prática — Filtro de Kalman e controle usando estado estimado

### Exercício 1.1 — Estimando estados com o filtro de Kalman

Foi adicionada uma configuração do `robot_localization` com um filtro EKF em duas dimensões. O filtro combina:

- odometria das rodas em `/diff_drive_base_controller/odom`;
- orientação e velocidade angular da IMU em `/imu/data`.

O estado estimado é publicado em:

```text
/odometry/filtered
```

Ele contém a pose estimada `(x, y, yaw)` e as velocidades filtradas. A configuração está em:

```text
src/model_description/model_description/src/meu_robo_control/config/ekf.yaml
```

Compile o pacote de controle:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build \
  --base-paths src/model_description/model_description/src/meu_robo_control \
  --packages-select meu_robo_control \
  --symlink-install
source install/setup.bash
```

Com o Gazebo e os controladores em execução, inicie o EKF em outro terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 launch meu_robo_control ekf.launch.py
```

Verifique a publicação e a taxa:

```bash
ros2 topic type /odometry/filtered
ros2 topic hz /odometry/filtered
ros2 topic echo /odometry/filtered --once
```

O tipo esperado é `nav_msgs/msg/Odometry`. Para observar os dados usados pelo filtro:

```bash
ros2 topic hz /diff_drive_base_controller/odom
ros2 topic hz /imu/data
```

O pacote `robot_localization` precisa estar instalado:

```bash
sudo apt update
sudo apt install ros-humble-robot-localization
```

### Exercício 2.1 — Trajetória em oito usando o estado estimado

Foi criado o launch `trajectory_estimated.launch.py`, que inicia o EKF e remapeia a entrada de odometria do `trajectory_node` para `/odometry/filtered`.

O experimento final deverá comparar no PlotJuggler:

```text
Estado real: ground truth publicado pelo Gazebo
Estado bruto: /diff_drive_base_controller/odom
Estado estimado: /odometry/filtered
Trajetória desejada: /ref_pose ou /trajectory_reference
```

Para executar a trajetória com o estado estimado:

```bash
ros2 launch meu_robo_control trajectory_estimated.launch.py
```

O launch normal continua usando a odometria bruta para comparação:

```bash
ros2 launch meu_robo_control trajectory.launch.py
```

Para aumentar o ruído, ajuste os valores `stddev` das tags de ruído da IMU, GPS, câmera ou lidar em `urdf/robot.urdf`, recompile `meu_robo_control` e reinicie o Gazebo. Registre os quatro estados no PlotJuggler para comparar o efeito do ruído e da filtragem.

Para o experimento temporário com ruído aumentado, o URDF está usando atualmente:

```text
IMU orientação:             stddev = 0.03
IMU velocidade angular:     stddev = 0.08
IMU aceleração linear:      stddev = 0.15
GPS horizontal:             stddev = 3.0 m
GPS vertical:               stddev = 5.0 m
```

Recompile e reinicie a simulação para aplicar o perfil:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build \
  --base-paths src/model_description/model_description/src/meu_robo_control \
  --packages-select meu_robo_control \
  --symlink-install
source install/setup.bash
```

Depois compare no PlotJuggler:

```text
Estado bruto:    /diff_drive_base_controller/odom
Estado estimado: /odometry/filtered
Referência:      /ref_pose ou /trajectory_reference
```

O EKF atual usa a odometria e a IMU. O GPS está com ruído aumentado para visualização, mas ainda não está incluído como entrada do EKF. Para retornar ao perfil original, restaure os `stddev` anteriores definidos na seção de sensores deste arquivo.

## Exercício 2.1 — Trajetória em oito

O nó `trajectory_node` gera a trajetória paramétrica:

```text
x_d(t) = A sin(Ωt)
y_d(t) = (B/2) sin(2Ωt)
```

Os valores padrão são `A = 1.0`, `B = 2.0` e `Ω = 0.5`. A execução usa o launch:

```bash
ros2 launch meu_robo_control trajectory.launch.py
```

O nó possui os modos:

- `open_loop:=true`: somente feedforward;
- `open_loop:=false`: realimentação com termo feedforward ponderado por `k_ff`.

Exemplo de malha aberta:

```bash
ros2 run meu_robo_control trajectory_node --ros-args \
  -p use_sim_time:=true \
  -p open_loop:=true \
  -p A:=1.0 -p B:=2.0 -p omega:=0.5 \
  -r /odom:=/diff_drive_base_controller/odom \
  -r /cmd_vel:=/cmd_vel
```

Exemplo realimentado sem feedforward (`Kff = 0`):

```bash
ros2 run meu_robo_control trajectory_node --ros-args \
  -p use_sim_time:=true \
  -p open_loop:=false -p k_ff:=0.0 \
  -r /odom:=/diff_drive_base_controller/odom \
  -r /cmd_vel:=/cmd_vel
```

Exemplo realimentado com feedforward (`Kff = 1`):

```bash
ros2 run meu_robo_control trajectory_node --ros-args \
  -p use_sim_time:=true \
  -p open_loop:=false -p k_ff:=1.0 \
  -r /odom:=/diff_drive_base_controller/odom \
  -r /cmd_vel:=/cmd_vel
```

O nó limita os comandos a `0.6 m/s` e `1.5 rad/s`. Ele publica a referência instantânea em `/ref_pose` para o PlotJuggler e o histórico acumulado em `/trajectory_reference` (`nav_msgs/msg/Path`) para o RViz2.

## Exercício 2.2 — PlotJuggler

Instale o PlotJuggler, se necessário:

```bash
sudo apt update
sudo apt install ros-humble-plotjuggler-ros
```

Inicie-o antes da missão ou trajetória:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run plotjuggler plotjuggler
```

Na seção `Streaming`, selecione `ROS2 Topic Subscriber`, clique em `Start` e adicione:

```text
/diff_drive_base_controller/odom
/goal_pose
/diff_drive_base_controller/cmd_vel_unstamped
/ref_pose
```

Para a missão, compare:

```text
/diff_drive_base_controller/odom → pose → pose → position → x/y
/goal_pose → pose → position → x/y
```

Para a trajetória, compare a odometria com `/ref_pose` no PlotJuggler ou use `/trajectory_reference` no display `Path` do RViz2.

### Visualizar a trajetória em oito no RViz2

O `trajectory_node` publica o histórico da referência desejada em:

```text
/trajectory_reference
```

Esse tópico usa `nav_msgs/msg/Path` e desenha o oito diretamente no RViz2.

Inicie o Gazebo e a trajetória:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meu_robo_control full_robot.launch.py
```

Em outro terminal:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meu_robo_control trajectory.launch.py
```

Confirme a publicação:

```bash
ros2 topic type /trajectory_reference
ros2 topic hz /trajectory_reference
```

Os resultados esperados são `nav_msgs/msg/Path` e aproximadamente 20 Hz.

Abra o RViz2:

```bash
rviz2
```

Se a área 3D do RViz2 ficar preta, especialmente no WSLg, feche instâncias antigas e inicie o RViz2 com renderização por software:

```bash
pkill -f rviz2

source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
export LIBGL_ALWAYS_SOFTWARE=1
export LIBGL_DRI3_DISABLE=1
export MESA_GL_VERSION_OVERRIDE=3.3

rviz2
```

Se a configuração anterior estiver corrompida, inicie com uma configuração limpa, preservando o backup:

```bash
mv ~/.rviz2 /tmp/rviz2_backup
rviz2
```

Configure `Global Options` com:

```text
Fixed Frame: odom
```

Depois clique em `Add`, escolha `By display type` e adicione `Path`. No campo `Topic`, selecione:

```text
/trajectory_reference
```

Defina `Alpha` como `1.0`, escolha uma cor visível e use `Line Width` próximo de `0.03`. Adicione também um display `Grid`, selecione `Plane: XY` e use `Cell Size: 1`. Para centralizar, clique com o botão direito na área 3D e escolha `Focus Camera`.

O display `Path` mostra o oito desejado no plano XY. A odometria real continua disponível em `/diff_drive_base_controller/odom` e pode ser comparada no PlotJuggler.

## Bônus — RMSE

Colete os dados de cada execução no PlotJuggler ou em um rosbag e calcule:

```text
RMSE = sqrt(mean((x_real - x_desejado)^2 + (y_real - y_desejado)^2))
```

Repita para:

1. malha aberta;
2. realimentação com `k_ff = 0`;
3. realimentação com `k_ff = 1`.

Use exatamente os mesmos valores de `A`, `B`, `omega` e o mesmo tempo de execução para que a comparação seja válida.

## Diagnóstico rápido

```bash
ros2 node list
ros2 topic list
ros2 topic info /diff_drive_base_controller/odom
ros2 topic info /diff_drive_base_controller/cmd_vel_unstamped
ros2 control list_controllers
```

Se o robô não aparecer, encerre instâncias antigas e inicie novamente:

```bash
pkill -f gzclient
pkill -f gzserver
ros2 launch meu_robo_control full_robot.launch.py
```

## Prática 04 — Sensores

### Exercício 1.1 — Adicionar sensores

O URDF agora inclui quatro sensores Gazebo ROS 2, cada um com um link visual próprio:

| Sensor | Link visual | Tópico | Tipo de mensagem | Frequência |
|---|---|---|---|---:|
| IMU | `imu_link` | `/imu/data` | `sensor_msgs/msg/Imu` | 100 Hz |
| GPS | `gps_link` | `/gps/fix` | `sensor_msgs/msg/NavSatFix` | 10 Hz |
| Câmera RGB frontal | `camera_link` | `/camera/image_raw` | `sensor_msgs/msg/Image` | 30 Hz |
| Câmera RGB frontal | `camera_link` | `/camera/camera_info` | `sensor_msgs/msg/CameraInfo` | 30 Hz |
| Lidar 2D frontal | `lidar_link` | `/scan` | `sensor_msgs/msg/PointCloud2` | 15 Hz |

Os sensores aparecem no robô como caixas coloridas: IMU azul, GPS amarelo, câmera preta e lidar verde. O Gazebo também mostra os feixes dos sensores quando `visualize` está habilitado.

Todos os sensores possuem ruído gaussiano configurado no URDF:

- IMU: ruído separado para orientação, velocidade angular e aceleração linear;
- GPS: ruído horizontal e vertical em metros;
- câmera: ruído gaussiano de imagem;
- lidar: ruído gaussiano nas distâncias.

### Verificar os sensores

Compile novamente o pacote depois de alterar o URDF:

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build \
  --base-paths src/model_description/model_description/src/meu_robo_control \
  --packages-select meu_robo_control \
  --symlink-install
source install/setup.bash
```

Reinicie o Gazebo para recarregar o modelo:

```bash
pkill -f gzclient
pkill -f gzserver
ros2 launch meu_robo_control full_robot.launch.py
```

Liste os tópicos dos sensores:

```bash
ros2 topic list | grep -E '/imu|/gps|/camera|/scan'
```

Confira os tipos:

```bash
ros2 topic type /imu/data
ros2 topic type /gps/fix
ros2 topic type /camera/image_raw
ros2 topic type /camera/camera_info
ros2 topic type /scan
```

Veja uma medição de cada sensor:

```bash
ros2 topic echo /imu/data --once
ros2 topic echo /gps/fix --once
ros2 topic echo /camera/camera_info --once
ros2 topic echo /scan --once
```

Para visualizar a imagem RGB, instale e execute o `rqt_image_view`:

```bash
sudo apt install ros-humble-rqt-image-view
ros2 run rqt_image_view rqt_image_view
```

Na janela, selecione `/camera/image_raw`. Para visualizar o PointCloud2 do lidar no RViz2:

```bash
rviz2
```

Adicione displays `Image` e `PointCloud2`, usando respectivamente `/camera/image_raw` e `/scan`.

### Exercício 1.2 — Visualização dos dados dos sensores

#### PlotJuggler — IMU e GPS

Com o Gazebo e os sensores em execução, abra o PlotJuggler:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
ros2 run plotjuggler plotjuggler
```

Na seção `Streaming`, selecione `ROS2 Topic Subscriber`, clique em `Start` e adicione:

```text
/imu/data
/gps/fix
```

No tópico `/imu/data`, visualize:

```text
orientation → x, y, z, w
angular_velocity → x, y, z
linear_acceleration → x, y, z
```

No tópico `/gps/fix`, visualize:

```text
latitude
longitude
altitude
position_covariance[0]
position_covariance[4]
position_covariance[8]
```

Para confirmar as frequências de publicação:

```bash
ros2 topic hz /imu/data
ros2 topic hz /gps/fix
```

#### RViz2 — câmera RGB e lidar

Abra o RViz2:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash
rviz2
```

Configure `Fixed Frame` como `base_link`. Adicione um display `Image` com o tópico:

```text
/camera/image_raw
```

Esse display mostra a imagem RGB frontal. Adicione um display `PointCloud2` com:

```text
/scan
```

Use `Style: Points` e um tamanho de ponto aproximado de `0.03`. O lidar deve aparecer como uma nuvem de pontos no arco frontal do robô.

Verifique os tipos e frequências:

```bash
ros2 topic type /camera/image_raw
ros2 topic type /scan
ros2 topic hz /camera/image_raw
ros2 topic hz /scan
```

Os tipos esperados são `sensor_msgs/msg/Image` e `sensor_msgs/msg/PointCloud2`. Se os sensores não aparecerem na posição correta, adicione um display `TF` e confira os frames `base_link`, `camera_link` e `lidar_link`.

Para converter a posição global do GPS para coordenadas locais `(X,Y,Z)`, use a origem geográfica como referência e aplique a aproximação local:

```text
X ≈ (longitude - longitude_0) · cos(latitude_0) · R
Y ≈ (latitude  - latitude_0) · R
Z = altitude - altitude_0
```

com os ângulos em radianos e `R = 6378137 m`. O nó `gps_to_local_node` já realiza essa conversão e publica `geometry_msgs/msg/PointStamped` em `/gps/position_local`.

Para executá-lo, escolha a origem geográfica do seu cenário. Por exemplo:

```bash
ros2 run meu_robo_control gps_to_local_node --ros-args \
  -p use_sim_time:=true \
  -p origin_latitude:=-23.550520 \
  -p origin_longitude:=-46.633308 \
  -p origin_altitude:=760.0
```

Ou use o arquivo de parâmetros e o launch:

```bash
ros2 launch meu_robo_control gps.launch.py
```

Edite `config/gps_params.yaml` antes de iniciar para colocar a latitude, longitude e altitude da origem. O resultado pode ser verificado com:

```bash
ros2 topic type /gps/position_local
ros2 topic echo /gps/position_local
```

Nesse frame ENU local, `X` é Leste, `Y` é Norte e `Z` é altitude relativa à origem, todos em metros.

## Trajetória em oito e uso opcional dos sensores

O ruído dos sensores também é opcional no launch do Gazebo. O arquivo
`robot.urdf` mantém os níveis de ruído configurados; `robot_no_noise.urdf` usa
os mesmos sensores com desvio padrão zero.

Para iniciar o robô com ruído, que é o padrão:

```bash
ros2 launch meu_robo_control full_robot.launch.py sensor_noise:=true
```

Para iniciar o robô sem ruído:

```bash
ros2 launch meu_robo_control full_robot.launch.py sensor_noise:=false
```

O mesmo argumento está disponível no launch básico:

```bash
ros2 launch meu_robo_control gazebo.launch.py sensor_noise:=false
```

Essa opção escolhe o URDF no momento da criação do robô. Portanto, encerre a
simulação atual e inicie uma nova para alternar entre os modos.

O controlador da trajetória em oito está em `trajectory_node`. Os parâmetros da
trajetória e do controlador ficam em:

```text
src/model_description/model_description/src/meu_robo_control/config/trajectory_params.yaml
```

Inicie a trajetória usando a odometria direta do controlador diferencial:

```bash
ros2 launch meu_robo_control trajectory.launch.py
```

Nesse modo, a pose usada pelo controlador vem de:

```text
/diff_drive_base_controller/odom
```

A IMU, o GPS, a câmera e o lidar não influenciam diretamente o controle.

Para executar a versão com fusão de sensores pelo `robot_localization`/EKF:

```bash
ros2 launch meu_robo_control trajectory_estimated.launch.py \
  use_sensor_fusion:=true
```

Nesse modo, a IMU e a odometria são combinadas pelo EKF, e o controlador usa:

```text
/odometry/filtered
```

Para executar o mesmo launch sem influência dos sensores, usando novamente a
odometria direta:

```bash
ros2 launch meu_robo_control trajectory_estimated.launch.py \
  use_sensor_fusion:=false
```

Resumo dos modos:

| Comando | Pose usada pelo controlador | Sensores influenciam? |
|---|---|---|
| `trajectory.launch.py` | `/diff_drive_base_controller/odom` | Não |
| `trajectory_estimated.launch.py use_sensor_fusion:=false` | `/diff_drive_base_controller/odom` | Não |
| `trajectory_estimated.launch.py use_sensor_fusion:=true` | `/odometry/filtered` | Sim, via EKF |

Durante a execução, compare os tópicos:

```bash
ros2 topic info /imu/data -v
ros2 topic info /diff_drive_base_controller/odom -v
ros2 topic info /odometry/filtered -v
ros2 topic echo /ref_pose
ros2 topic echo /real_pose
```

Para calcular o RMSE da trajetória, execute em outro terminal:

```bash
ros2 run meu_robo_control rmse_node
```

Não execute `trajectory.launch.py`, `trajectory_estimated.launch.py`,
`mission.launch.py` e `maneuver_mission.launch.py` ao mesmo tempo, pois eles
podem publicar comandos simultaneamente em `/cmd_vel`.

## SLAM 2D e experimentos de ruído

> **Roteiro antigo:** os exemplos desta seção com `odom_noise:=true` não são
> mais executáveis. Use `motion_noise:=true` no bringup e `odom_noise:=false`
> no SLAM; a comparação antiga precisa ser redesenhada para esse modelo.

O Lidar 2D publica `sensor_msgs/LaserScan` em `/lidar_plugin/out` (tópico
efetivamente gerado pelo plugin do Gazebo). O URDF
`robot_no_noise.urdf` usa medições ideais; `robot.urdf` aplica ruído gaussiano
ao LiDAR. A odometria do controlador é uma estimativa relativa das rodas; não é
a pose real do Gazebo. Os experimentos antigos usavam `odom_noise_node` para
perturbar incrementos, mas essa opção foi desativada por inconsistência com a
TF; no perfil atual, a incerteza de movimento é aplicada ao comando físico.

Instale o SLAM Toolbox caso ainda não esteja disponível:

```bash
sudo apt update
sudo apt install ros-humble-slam-toolbox
```

Use o cenário ampliado, com paredes externas e obstáculos distribuídos:

Sempre reinicie os processos nesta ordem. Isso evita que o `slam_toolbox` use
um relógio ou uma árvore TF antiga:

```bash
pkill -f rviz2
pkill -f explorer_node
pkill -f slam_toolbox
pkill -f gzserver
pkill -f ros2.launch
```

1. Inicie o Gazebo e o robô:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meu_robo_control full_robot.launch.py \
  world:=$(ros2 pkg prefix meu_robo_control)/share/meu_robo_control/worlds/slam_large.world \
  sensor_noise:=false \
  gui:=false
```

2. Em um segundo terminal, inicie o SLAM:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meu_robo_control slam.launch.py odom_noise:=true
```

3. Em um terceiro terminal, inicie a exploração autônoma:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

ros2 launch meu_robo_control explorer.launch.py
```

4. Somente depois abra o RViz2:

```bash
source /opt/ros/humble/setup.bash
source ~/ros2_ws/install/setup.bash

rviz2
```

No RViz2, configure `Fixed Frame` como `map` e adicione `/map`,
`/lidar_plugin/out`, `TF` e `RobotModel`. Verifique a árvore antes de iniciar
o experimento:

```bash
ros2 run tf2_ros tf2_echo map base_link
```

Deve existir continuamente a cadeia:

```text
map -> odom -> base_link -> lidar_link
```

Para comparar os três casos, mantenha a mesma ordem acima e altere apenas os
parâmetros:

```bash
# 1) Lidar ideal + odometria ground truth
sensor_noise:=false
ros2 launch meu_robo_control slam.launch.py odom_noise:=false

# 2) Lidar ruidoso + odometria ground truth
# reinicie o Gazebo com sensor_noise:=true:
ros2 launch meu_robo_control slam.launch.py odom_noise:=false

# 3) Lidar ruidoso + odometria ruidosa
ros2 launch meu_robo_control slam.launch.py odom_noise:=true
```

Nos casos 2 e 3, `sensor_noise:=true` deve ser usado ao iniciar o Gazebo. O
caso 3 publica a odometria relativa ruidosa em `/odom_noisy`. O SLAM publica o
mapa em `/map` e a transformação `map -> odom`.

Para salvar o mapa construído:

```bash
ros2 run nav2_map_server map_saver_cli -f ~/mapa_slam
```

### Exploração autônoma

O `explorer_node` movimenta o robô sem teclado usando somente o Lidar 2D. Ele
avança, detecta obstáculos, gira para o lado com maior espaço e publica em
`/diff_drive_base_controller/cmd_vel_unstamped`.

Com o Gazebo e o SLAM já iniciados, execute:

```bash
ros2 launch meu_robo_control explorer.launch.py
```

Ou diretamente:

```bash
ros2 run meu_robo_control explorer_node \
  --ros-args \
  --params-file $(ros2 pkg prefix meu_robo_control)/share/meu_robo_control/config/explorer_params.yaml
```

Para interromper o mapeamento, use `Ctrl+C`; o nó envia velocidade zero ao
finalizar. O mapa é atualizado enquanto o robô percorre o cenário.

### Robô sequestrado

Com o caso 3 em execução e o mapa visível no RViz, pause o Gazebo pelo botão
Pause. Selecione o modelo `meu_robo` na interface, use a ferramenta de
translação e mova-o para o outro lado do mapa. Retome a simulação. O SLAM deve
relocalizar o robô por correspondência entre `/lidar_plugin/out` e o mapa; a recuperação é
avaliada observando a transformação `map -> odom`, não uma posição GPS.

