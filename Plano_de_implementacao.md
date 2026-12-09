O projeto consiste em integrar o robô existente ao desafio de transporte no galpão, usando **Nav2 para navegação** e uma **árvore de comportamentos para planejar e executar a missão**. A prioridade é conseguir uma execução completa e repetível com ruído, incluindo o replanejamento após o bloqueio de uma estação.

O plano abaixo combina as exigências do [PDF de instruções](/home/vick/ros2_ws/Instrucoes_Projeto_ROB_2026-2.pdf) com o [README do desafio](https://github.com/davihdsantos/warehouse_task_challenge). O repositório do desafio é parte essencial do enunciado: ele define interfaces, tarefas, eventos e pontuação que não aparecem detalhados nos slides.

No workspace atual já existem descrição do robô, Gazebo Classic, controle diferencial, sensores, SLAM e nós de controle. Existe também um explorador reativo, mas **não foram encontrados arquivos de configuração do Nav2 nem uma árvore de comportamentos para a missão**. O pacote `warehouse_task_challenge` e o mundo AWS foram instalados e compilados; a integração em execução com o robô ainda será feita na etapa 2.

## 1. Entender a prova e preparar o ambiente

### O que precisa acontecer

O robô parte de `HOME`, visita estações de coleta, entrega e inspeção, e informa suas decisões ao avaliador. O avaliador valida as operações pela pose real do modelo no Gazebo; a navegação física fica por conta do grupo. As operações de coleta e entrega são lógicas: não é necessário implementar braço ou movimentar caixas.

A missão começa com cinco tarefas:

| Tarefa | Operação | Estação | Dependência |
|---|---|---|---|
| T1 | Coletar SKU-A | `RACK_A` | — |
| T2 | Entregar SKU-A | `PACK_A` | T1 |
| T3 | Coletar SKU-B | `RACK_B` | — |
| T4 | Entregar SKU-B | `PACK_A` | T3 |
| T5 | Inspecionar | `AUDIT` | — |

Por padrão, 45 segundos após o início, `PACK_A` é bloqueada, entregas pendentes são redirecionadas para `PACK_B` e surgem T6 e T7, com T7 dependente de T6. O planejador precisa obter a missão atualizada, enviar uma nova ordem e reconhecer o replanejamento. T2 ou T4 já concluídas permanecem concluídas. [Fonte: README do desafio](https://github.com/davihdsantos/warehouse_task_challenge).

### Checklist

- [X] Confirmar os integrantes e a data de apresentação atribuída ao grupo: **07/12/2026 ou 09/12/2026** (Dia selecionado: 09/12/2026).
- [X] Caso seja um grupo novo, responder ao formulário indicado nos slides.
- [X] Fixar uma versão dos repositórios do desafio e do mundo AWS, registrando os commits usados.
- [X] Instalar o pacote do desafio e o mundo AWS conforme o README oficial.
- [X] Instalar as dependências ROS necessárias com `rosdep`, com a exceção de chave documentada abaixo.
- [X] Compilar primeiro o desafio e depois integrar o pacote do robô no workspace. A integração em execução permanece na etapa 2.
- [X] Registrar dependências ausentes, versões e correções no README do grupo.

O projeto atual usa ROS 2 Humble e Gazebo Classic 11, compatíveis com o ambiente indicado pelo desafio. Antes de integrar, convém revisar a estrutura de pacotes aninhados do workspace: a documentação local compila `meu_robo_control` com um `--base-paths` específico. Uma compilação geral deve ser testada para garantir que o `colcon` descubra tanto o robô quanto o desafio.

Versões fixadas em `dependencias.repos`: desafio, branch `main`, commit `866d0e0f92c9d7fbb3badd765d699b24f1a9a9b2`; mundo AWS, branch `ros2` indicada pelo README do desafio, commit `ee0af733315e78432408c3cd98d378ecee5f767c`. Os clones ficam em `src/` e não são incorporados ao Git deste projeto; o manifesto permite reproduzi-los com `vcs import src < dependencias.repos` (requer `vcstool`).

O `rosdep` não resolve a chave `ament_python` declarada pelo desafio. As demais dependências foram verificadas incluindo explicitamente o pacote aninhado do robô, com `rosdep install --from-paths src src/model_description/model_description/src/meu_robo_control --ignore-src -r -y --rosdistro humble --skip-keys ament_python`. O ambiente possui as ferramentas ament/colcon; a compilação do desafio é a verificação prática dessa exceção.

O mundo e o desafio foram compilados com `--packages-up-to warehouse_task_challenge`; em seguida, `meu_robo_control` foi compilado por seu caminho explícito. Os três pacotes e seus launches foram encontrados após carregar `install/setup.bash`. O procedimento está no [README do grupo](src/model_description/README.md).

**Critério de conclusão:** os pacotes são encontrados pelo ROS 2 e compilam em uma instalação limpa, com os passos registrados.

## 2. Carregar o mundo e inserir o robô

O launch do desafio inicia o mundo, o avaliador, os marcadores e os obstáculos móveis. O robô é carregado separadamente pelo grupo. O launch atual do robô, [full_robot.launch.py](/home/vick/ros2_ws/src/model_description/model_description/src/meu_robo_control/launch/full_robot.launch.py), também inicia o Gazebo. Portanto, será necessário criar uma opção ou launch para **inserir o robô em um Gazebo já iniciado**.

### Checklist

- [X] Iniciar a arena do desafio e verificar se o mundo e os marcadores aparecem.
- [X] Separar o bringup do robô em duas responsabilidades: iniciar o simulador e inserir/configurar o robô.
- [ ] Inserir o robô próximo de `HOME=(0,0)`, em espaço livre.
- [X] Usar o mesmo nome de modelo no spawn e no argumento `robot_name` da arena: `meu_robo`.
- [X] Garantir que haja apenas um `gzserver`, um robô e uma instância de cada controlador na execução verificada.
- [X] Confirmar que `/gazebo/model_states` contém o nome correto do robô.
- [ ] Conferir visualmente os pontos das estações e sua acessibilidade.
- [X] Confirmar que o plano horizontal do LiDAR intercepta a geometria dos obstáculos móveis.
- [ ] Documentar qualquer ajuste necessário às estações, explicando o motivo e preservando as regras do desafio.

Progresso: `./iniciar_arena.sh` inicia a arena, aguarda os oito marcadores e
abre a interface em processo separado. O servidor, o avaliador, os modelos do
galpão e os oito marcadores foram confirmados; uma captura da janela mostrou o
galpão e várias placas, mas não todas as estações. `spawn_robot.launch.py` foi testado na arena e ativou os dois
controladores. Detalhes no README.

O spawn foi configurado explicitamente em `x=0.0`, `y=0.0`, coincidente com
`HOME`. O robô já estava em movimento durante esta verificação; falta confirmar
visualmente a área livre na pose inicial, sem interromper a exploração atual.
Foram observados um `gzserver`, um modelo `meu_robo`, um publicador de estado e
uma instância ativa de cada controlador. O parâmetro do avaliador também era
`meu_robo`. Esses números descrevem a execução atual e devem ser rechecados após
reiniciar a simulação.

Verificação adicional: `/gazebo/model_states` publicou um `meu_robo` e os oito
marcadores nas coordenadas de `stations.json`; o avaliador confirmou
`robot_name=meu_robo`. Uma captura da janela mostrou o galpão e várias placas,
mas a vista não cobriu todas as estações nem comprovou sua acessibilidade.

Geometria do LiDAR: o TF `base_link → lidar_link` foi alterado de 0,19 m
para 0,24 m em Z, eliminando retornos laterais do próprio robô em mundo vazio.
Com a altura anteriormente medida de `base_link` de aproximadamente 0,034 m,
o plano fica a cerca de 0,274 m do piso. As colisões dos três obstáculos ocupam, respectivamente,
Z=0,02–0,98 m, Z=0,02–1,04 m e Z=0,02–0,94 m. O plano cruza as três faixas;
isso não substitui um teste de detecção pelo `LaserScan` em movimento.

Estações: nenhum ajuste de coordenadas foi realizado ou comprovado necessário.
A acessibilidade completa ainda não foi validada; qualquer ajuste posterior deve
ser justificado por medições e preservar as regras e a tolerância do desafio.

Comandos úteis de diagnóstico:

```bash
ros2 control list_controllers
ros2 topic echo /gazebo/model_states --once
ros2 service list | grep challenge04
ros2 topic list | grep -E 'scan|lidar|odom|clock'
```

O README do desafio permite ajustar as coordenadas de aproximação em `stations.json` quando necessário. Antes de alterar, verificar se o problema decorre de desalinhamento de frames, footprint ou mapa. [Fonte: README do desafio](https://github.com/davihdsantos/warehouse_task_challenge).

**Critério de conclusão:** o robô aparece próximo a `HOME`, responde a comandos de movimento e o avaliador identifica sua pose.

## 3. Validar sensores, odometria e incertezas

Os slides exigem ruído considerável nos sensores **e no movimento**. O projeto atual possui URDFs com e sem ruído e um nó para adicionar ruído à odometria. É preciso verificar experimentalmente o que cada mecanismo altera: ruído na estimativa de odometria, sozinho, não demonstra necessariamente incerteza no movimento físico.

### Checklist

- [X] Confirmar o tipo e a taxa do LiDAR efetivamente publicado; o roteiro local indica `LaserScan` em `/lidar_plugin/out`.
- [X] Verificar alcance, campo de visão e frame do LiDAR.
- [X] Confirmar a publicação de odometria, IMU e `/clock`.
- [X] Medir o comportamento do robô sob comandos repetidos e verificar a diferença entre movimento real e estimado.
- [ ] Identificar onde o ruído de movimento será aplicado e garantir que a configuração usada na avaliação mantém incerteza considerável.
- [X] Conferir a cadeia TF: `map → odom → base_link → lidar_link`.
- [X] Garantir um único publicador para cada transformação dinâmica, especialmente `odom → base_link`, na configuração testada.
- [X] Usar `use_sim_time:=true` nos nós próprios que dependem do relógio da simulação.
- [ ] Guardar os parâmetros de ruído usados na execução final. Perfil previsto e registro de ensaio preliminar disponíveis em `PERFIL_EXECUCAO_FINAL.md`; confirmar e salvar os valores efetivos na execução final da missão.

Auditoria em simulação isolada: controlador diferencial publica `odom → base_link`,
SLAM publica `map → odom` e `robot_state_publisher` publica as transformações
das rodas e dos sensores. `ekf.yaml` mantém `publish_tf: false`. A árvore foi
verificada em execução; a unicidade depende de não iniciar instâncias extras ou
um segundo localizador. `robot_state_publisher`, nó de perturbação, controlador
e SLAM reportaram `use_sim_time=true`. O explorador também foi configurado para
relógio de simulação. O watchdog usa relógio monotônico e foi testado com a
simulação pausada. O avaliador externo conserva seu próprio relógio de parede.

Validação parcial em 02/12/2026, na arena isolada (sem iniciar a prova):
`motion_noise_node` confirmou `enabled=true`, `linear_gain_stddev=0.20` e
`angular_drift_per_linear=0.20`. Três comandos curtos de 0,08 m/s por 1,5 s
de tempo real produziram deslocamentos reais de 0,0103, 0,0097 e 0,0113 m;
a odometria indicou 0,0609, 0,0611 e 0,0644 m. O perfil perturba os comandos,
mas a intensidade efetiva no movimento não foi validada com comparação
controlada em poses equivalentes; a divergência entre deslocamentos requer
investigação antes de aceitar o perfil para a entrega.

Em ensaio limitado a 15 s, `mission.launch.py` declarou os waypoints 1 e 2
alcançados e enviou o terceiro, baseado na odometria. O teste foi interrompido
por tempo; não comprova chegada física nem conclusão da missão. A missão
logística do desafio ainda não está integrada ao avaliador, Nav2 e árvore de
comportamentos, e portanto não foi executada ou pontuada.

Medição na arena durante aproximadamente 25 s de tempo real: o tópico
`/lidar_plugin/out` publicou `sensor_msgs/msg/LaserScan` a cerca de 11,49 Hz
em tempo real; a taxa configurada é 15 Hz no tempo de simulação. O scan contém
720 amostras, frame `lidar_link`, intervalo de alcance declarado de 0,12–12 m
e ângulos de -1,5708 a +1,5708 rad (aproximadamente 180°). Foram recebidas
mensagens de `/imu_plugin/out` (~75,06 Hz),
`/diff_drive_base_controller/odom` (~38,85 Hz) e `/clock` (~7,83 Hz), também
medidas em tempo real. As taxas variam com a velocidade da simulação e a carga;
os limites de alcance são os informados pelo sensor, não um teste de precisão.

Experimento na arena: três comandos consecutivos de 0,08 m/s durante 1,5 s de
tempo real, com pausa de 1 s, sem outros publicadores de velocidade. A distância
medida pelo Gazebo em cada tentativa foi 0,0007 m, 0,0006 m e 0,0006 m;
a odometria das rodas indicou 0,0481 m, 0,0473 m e 0,0465 m. O LiDAR indicava
mais de 0,75 m no setor frontal testado. A causa da divergência não foi
determinada: verificar colisões laterais, contato das rodas e deslizamento antes
de considerar o movimento adequado. As medidas são deslocamentos entre início
e fim, e o comando foi temporizado em tempo real, não na simulação.

Com `slam.launch.py odom_noise:=false`, foi possível consultar a transformação
`map → lidar_link` e, em verificação anterior, `base_link → lidar_link`; a
cadeia estava disponível na sessão testada. Uma nova verificação será necessária
com a solução de localização e o Nav2 finais.

Atualização em 04/12/2026: o explorador agora verifica progresso usando TF e
mudança entre scans, interrompe em dados antigos ou insuficientes, alterna
giros de recuperação e limita tentativas. O sensor traseiro e a ré automática
foram posteriormente removidos; o nó para se não houver espaço para girar.
Na integração com o warehouse, detectou falta de progresso e interrompeu por
falta de espaço para girar; não demonstrou saída de todas as obstruções.
Uma nova medição em mundo livre com a esfera experimental sem atrito está em
`registros_ruido/odometria_caster_2026-12-04/RESULTADO.md`; os URDFs de
produção não definem essa propriedade de atrito zero; posteriormente, o script
inserir_robo.sh passou a aplicar `caster_frictionless:=true` à descrição ativa.
O desempenho desse perfil em curvas e no warehouse ainda precisa de validação.

Investigação de contato em 02/12/2026: em quatro repetições com o modelo
original, a distância real média foi 0,33705 m, a odometria 0,45827 m e o
arco das rodas 0,45829 m. Gazebo reportou contatos das duas rodas e da esfera
fixa com o piso. Uma variante diagnóstica com atrito zero somente na esfera
reduziu a diferença média em três avanços sequenciais: real 0,60309 m e
odometria 0,59333 m. Isso aponta forte contribuição do arrasto da esfera,
sem comprovar desempenho no galpão ou em curvas. O URDF de produção não foi
alterado. Detalhes: `registros_ruido/investigacao_contato_2026-12-02/`.

Comparação controlada posterior em mundo livre: com o mesmo comando de
0,2 m/s por 3 s simulados e Gazebo reiniciado, sem ruído o deslocamento real
foi 0,3446 m e a odometria 0,4666 m; com ruído, 0,3415 m e 0,4649 m.
A diferença persiste sem perturbação; ainda é necessário investigar sua causa e
repetir no galpão. Método e dados: `registros_ruido/comparacao_movimento_2026-12-02/`.

Incerteza de movimento: `motion_noise_node` perturba os comandos antes do
controlador de rodas, com desvios relativos de 20% por padrão. Em teste isolado,
foram observadas variações de comando e deslocamento físico, além de parada por
timeout. A fonte única de odometria e TF `odom → base_link` é o controlador
diferencial; SLAM usa essa TF. O modo antigo `odom_noise:=true` foi desativado
por inconsistência de TF. Ainda é necessário validar a intensidade e a execução
da missão no galpão, cuja movimentação apresentou divergência anterior.

```bash
ros2 topic type /lidar_plugin/out
ros2 topic hz /lidar_plugin/out
ros2 topic hz /clock
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link lidar_link
```

Se for usado EKF ou o nó de odometria ruidosa, revisar quem publica `odom → base_link`: o controlador diferencial atual está configurado para publicá-la. Duas fontes simultâneas para a mesma TF causam inconsistência.

**Critério de conclusão:** sensores e TF funcionam continuamente e a configuração final de ruído está identificada e reproduzível.

## 4. Criar o mapa e configurar a localização

A abordagem recomendada para a prova é mapear o galpão antes da execução e navegar com mapa salvo e localização. O projeto já possui configuração de `slam_toolbox`, que pode servir de ponto de partida. Será necessário validar se ela funciona no warehouse e sob os níveis de ruído escolhidos.

### Checklist de mapeamento

- [X] Executar o robô no warehouse com LiDAR e odometria funcionando.
- [X] Configurar o `slam_toolbox` para o tópico de `LaserScan` e os frames reais.
- [ ] Percorrer corredores e regiões das estações, fechando ciclos quando possível.
- [X] Salvar o mapa e sua configuração (captura parcial para testes de localização; validar ou substituir antes da missão final).
- [ ] Conferir paredes, estantes, passagens e áreas livres no RViz.
- [ ] Verificar se o mapa cobre todas as estações necessárias.
- [X] Registrar resolução e origem do mapa provisório escolhido.
- [ ] Confirmar e registrar a versão do mundo efetivamente usada ao gerar o mapa provisório.

**Mapa provisório para iniciar a localização:**
`mapas/mapeamento_20261208_135821/mapa.yaml`, com imagem `mapa.pgm`,
parâmetros ativos e grafo serializado no mesmo diretório. O YAML registra
resolução de `0,05 m/pixel` e origem `[-5,92, -8,82, 0]` no frame do mapa;
essa origem, por si só, não define a transformação entre `map` e `world`.
O ambiente está fixado no commit AWS
`ee0af733315e78432408c3cd98d378ecee5f767c` e no commit do desafio
`866d0e0f92c9d7fbb3badd765d699b24f1a9a9b2`. A captura não registrou esses
commits no momento da geração, portanto ainda é necessário confirmar sua
proveniência antes de declarar a versão do mundo comprovada para esse mapa.

É possível avançar com `map_server` e AMCL usando essa captura para testes
provisórios. O percurso pelas regiões das estações, a inspeção visual, a
cobertura e a validação para a missão final continuam pendentes. O mapa
resgatado em `mapas/resgate_20261208_155059/` é uma alternativa parcial,
publicada antes da interrupção do SLAM e sem grafo serializado.

Em 08/12/2026 foi acrescentada uma recuperação por avanço curto em arco,
sem ré, quando há espaço à frente e no lado escolhido. No canto observado,
o LiDAR indicou aproximadamente 0,657 m à frente, 0,179 m à esquerda e
mais de 2 m à direita; um teste automatizado com esses valores confirmou a
escolha de avançar para a direita. Em um ensaio no warehouse, após reiniciar
o explorador, o robô seguiu em movimento, mas parou em outra região sem
espaço observado. O comportamento ainda não garante saída do canto ou cobertura.

Novo ensaio com explorador atualizado em 04/12/2026: detectou-se que o LiDAR
no modelo original media cerca de 0,125 m nos dois lados mesmo em mundo vazio.
A elevação de 0,19 para 0,24 m eliminou esses retornos no teste isolado. Com o
LiDAR elevado e o explorador atualizado, o robô fez uma tentativa de giro e
depois entrou em `HALTED` por espaço insuficiente; menor distância a `RACK_B`
observada em 80 s: 2,127 m. Não se demonstrou chegada às estações ou ciclo.
Captura, parâmetros e grafo: `mapas/ensaio_explorer_atualizado_2026-12-04/lidar_ajustado/`.
As janelas e trajetórias diferem das do teste anterior, não permitindo afirmar
melhoria de cobertura. O mapa continua parcial.

Ensaio adicional em 04/12/2026: o explorador percorreu um trecho e se aproximou
da região de `RACK_B`, mas a menor distância observada foi 1,60 m; o robô ficou
praticamente parado por mais de 40 s perto de `(4,709, -0,590)` em `world`.
Não foi demonstrada visita às estações nem fechamento de ciclo. A captura
parcial, parâmetros ativos e grafo foram salvos em
`mapas/ensaio_2026-12-04/final_parcial/`, com física pausada. O script
`./salvar_mapa.sh [diretorio]` permite salvar novas capturas sem sobrescrever.
O mapa precisa ser refeito ou complementado e validado antes da prova.

Ensaio em 02/12/2026: o robô operou no warehouse com `/lidar_plugin/out`,
`/diff_drive_base_controller/odom` e `/map`. Em uma janela de 35 s foram
recebidos 517 scans, 1.731 odometrias e 36 mapas; o LiDAR usou `lidar_link`.
O SLAM foi configurado com `map`, `odom`, `base_link`, alcance de 0,12–12 m e
tempo de simulação. O explorador percorreu uma região, mas nessa amostra a
distância real mínima a `RACK_A` e `RACK_B` foi 5,26 m e 2,64 m; não se
comprovou visita às estações ou fechamento de ciclo. Outro trecho de 35 s foi
ainda mais distante das estações. O explorador reativo não planeja cobertura.

O mapa `mapas/warehouse_parcial_2026-12-02.yaml` e sua imagem foram salvos
antes de reiniciar o SLAM com alcance mínimo ajustado. São apenas evidência
preliminar; não foram validados para navegação nem demonstram cobertura ou
fechamento de ciclo. O percurso completo permanece pendente.

### Checklist de localização

- [X] Configurar `map_server` e AMCL com o mapa salvo (parâmetros de ruído ainda sujeitos à validação na missão).
- [X] Inicializar a pose do robô perto de `HOME` em ensaio isolado.
- [ ] Validar a sobreposição do LiDAR com o mapa em vários pontos do galpão (ensaiada em sete regiões; discrepâncias em RACK_A e áreas desconhecidas próximas de RACK_D).
- [ ] Confirmar que a localização continua coerente depois de curvas e percursos longos (ensaios de 6,13 m e 14,0 m passaram, mas houve perda em operação posterior).
- [X] Definir explicitamente a relação entre as coordenadas das estações no frame `world` e o frame `map` para o mapa usado.

Em 08/12/2026, `iniciar_localizacao.sh` iniciou `map_server`, AMCL e o
gerenciador de ciclo de vida com o mapa provisório; os nós ficaram ativos e
usaram tempo de simulação. O AMCL consumiu `/lidar_plugin/out`, e uma pose
inicial estimada a partir do alinhamento do scan com o mapa foi aceita. Em um
percurso curto próximo de HOME, com avanço e giro, a comparação entre pontos
válidos do LiDAR e os obstáculos no mapa apresentou proporção entre 94% e 100%
dos pontos a menos de 0,20 m da ocupação mais próxima. Os quatro pontos medidos
ficaram próximos entre si e não comprovam localização em vários locais do
galpão nem depois de percursos longos. Os dados estão em
`diagnosticos/localizacao_20261208/resultados_ensaio.json`.

A calibração `map ← world` foi refinada pelo alinhamento independente de scans
em seis posições e conferida em sete, resultando em translação `(1,7705 m,
2,4584 m)` e rotação `-0,1585 rad`. Os sete ajustes apresentaram dispersão
máxima aproximada de 0,055 m em x, 0,032 m em y e 0,012 rad em orientação.
Valores, mapa associado e frames estão em
`config/transformacao_world_map.yaml`; `./converter_estacoes.sh` converte os
pontos sem criar publicador adicional de TF. A estimativa anterior `(1,58 m,
2,46 m, -0,145 rad)` foi substituída pela calibração multiponto.

Com essa relação, dois percursos contínuos guiados pela pose real do simulador
para fins de teste cobriram 6,13 m e 14,0 m, com curvas. No segundo percurso,
HOME → RACK_A → AUDIT → PACK_A → HOME, 86 amostras apresentaram diferença de
posição AMCL em relação à referência convertida de 0,072 m em média e 0,163 m
no máximo; maior diferença angular foi 0,038 rad. Esse ensaio não valida
navegação autônoma. `./definir_pose_inicial.sh --home` inicializa o AMCL para
o robô em HOME com orientação zero no mundo.

Os scans foram também comparados com a grade em posições de estações após
reposicionamento no simulador e reinicialização do AMCL. RACK_C ficou em área
conhecida após a calibração; uma consulta posterior à grade ROS mostrou a célula
da meta de RACK_D como livre, mas com áreas desconhecidas próximas. RACK_A teve
cerca de 80% dos raios amostrados a menos de 0,20 m de ocupação. Portanto, a
validação completa da sobreposição e o uso do mapa na missão permanecem
pendentes. Resultados em `diagnosticos/localizacao_20261208/`.

Em uma sessão posterior com teleop, a localização se perdeu: a pose do AMCL
ficou aproximadamente 7,5 m distante da pose real convertida do simulador,
embora a TF continuasse atualizada. A causa da perda não foi confirmada.
A pose foi reinicializada manualmente, apenas para diagnóstico, usando a pose
do simulador convertida para `map`; após isso, durante cerca de 12 s parado,
a diferença ficou abaixo de 0,03 m e cerca de 86–87% dos pontos amostrados do
LiDAR ficaram a menos de 0,20 m de uma ocupação no mapa. Essa reinicialização
com pose real não é uma solução autônoma para a missão. Os percursos anteriores
não garantem recuperação nem robustez em outros trajetos; a validação da
localização permanece pendente.

Esse último item é crítico: as estações do desafio estão em coordenadas `world`, enquanto as metas do Nav2 normalmente serão enviadas em `map`. É preciso medir e aplicar a transformação apropriada, ou gerar um mapa cuja origem tenha relação conhecida com o mundo. Apenas copiar `(x, y)` para uma meta em `map` pode levar o robô ao lugar errado.

**Critério de conclusão:** o robô se localiza no mapa e uma coordenada de estação convertida para `map` corresponde visualmente à estação no Gazebo.

## 5. Configurar o Nav2

A navegação precisa planejar rotas pelo mapa, acompanhar a trajetória e reagir aos obstáculos móveis detectados pelo LiDAR. O explorador reativo já existente pode ajudar nos primeiros testes de sensores, mas a entrega pede configuração do Nav2.

### Configuração técnica

Criar um arquivo como `config/nav2_params.yaml` e um launch de bringup para:

- `map_server` e localização;
- `planner_server`, para gerar o caminho global;
- `controller_server`, para acompanhar o caminho;
- costmaps global e local;
- `behavior_server` e `bt_navigator`, para a navegação e recuperações;
- lifecycle manager, para inicialização coordenada.

A árvore interna do Nav2 trata a execução da navegação; a árvore da missão, descrita na próxima etapa, deve decidir **qual tarefa executar e quando replanejar**.

### Checklist

- [X] Configurar `robot_base_frame`, frame global, tópico de odometria e tempo de simulação.
- [X] Definir o `footprint` a partir das dimensões reais do robô, incluindo margem.
- [X] Configurar a camada estática do costmap global e a camada de obstáculos (marcação e limpeza testadas nos três modelos do desafio).
- [X] Configurar no costmap local o `LaserScan` correto, com marcação e limpeza de obstáculos (testadas nos três modelos do desafio).
- [X] Ajustar inflação para manter distância das estantes sem fechar os corredores das rotas testadas.
- [X] Ajustar velocidades e acelerações para a base diferencial nas condições testadas.
- [X] Remapear a saída de velocidade do Nav2 para `/cmd_vel` (entrada do nó de perturbação) e confirmar que o tipo de mensagem é compatível.
- [ ] Garantir que nenhum outro nó publique comandos de movimento durante a missão.
- [X] Bloquear o encaminhamento ao controlador quando um publicador concorrente for detectado durante a navegação, após a descoberta pelo ROS.
- [X] Ajustar tolerâncias de chegada: a posição real precisa ficar dentro da tolerância do avaliador, cujo padrão é **0,65 m**; usar uma meta de navegação mais restrita, com margem para erro de localização.
- [X] Testar navegação para cada estação individualmente, com ruído.
- [X] Testar passagem diante dos três tipos de obstáculos móveis sem usar o tópico de diagnóstico deles como sensor, nos cenários controlados.
- [ ] Demonstrar espera segura diante de bloqueio persistente e retomada após a liberação.
- [X] Testar cancelamento de meta e parada após o cancelamento.
- [X] Testar recuperação e parada segura quando uma rota falhar, para uma meta fora do mapa.

Configuração atual em `config/nav2_params.yaml`: footprint retangular
`0,54 × 0,49 m`, incluindo margem sobre chassi e rodas; costmap global em
`map`, local em `odom`, fonte `/lidar_plugin/out`, velocidade máxima inicial
de `0,12 m/s` no comando e tolerância de posição de `0,20 m`. As árvores de navegação não
incluem recuperação de ré. `iniciar_navegacao.sh` impede a inicialização se
houver publicador de `/cmd_vel` ou nós incompatíveis antes do bringup. Durante
a navegação, habilita uma proteção no nó de perturbação que bloqueia a saída
ao controlador se detectar outro publicador. A descoberta ROS não é instantânea
e a proteção não impede outro processo de publicar. No ensaio, o único
publicador autorizado foi `velocity_smoother`, em `geometry_msgs/Twist`.

**Primeiro ensaio, antes da atualização:** o Nav2 declarou sucesso
para uma meta a cerca de 0,7 m, mas o robô não chegou. O log registrou TF
antiga e os servidores de controle e planejamento travaram ao encerrar. O
ambiente usava `tf2` e `tf2_ros` 0.25.23; há um
[defeito conhecido nessa versão](https://github.com/ros2/geometry2/issues/992)
que pode produzir bloqueio de TF e apresenta sintomas compatíveis. A ligação
com esta falha ainda precisa ser confirmada após atualizar para 0.25.24 ou
superior e repetir os testes. `iniciar_navegacao.sh` bloqueia as versões
anteriores; `enviar_meta.sh` também verifica a pose após o resultado, mas isso
não protege clientes que chamem a ação diretamente. Evidências em
`diagnosticos/nav2_20261208/`. A repetição após a atualização está descrita
abaixo; os demais itens permanecem necessários antes da missão final.

**Repetição após atualização:** com `tf2` e `tf2_ros` 0.25.24, os nós foram
reiniciados em arena isolada. A meta curta foi concluída: a distância real à
meta em amostra posterior foi 0,086 m, com tolerância configurada de 0,20 m.
O cancelamento via `Ctrl+C` foi corrigido e aceito; após a parada, o robô
deslocou-se 0,0076 m em cinco segundos. Os três obstáculos foram colocados
separadamente diante do robô parado e removidos: as células observadas nos
costmaps local e global passaram de custo 0 para 100 e retornaram a 0.

Um carrinho foi movido transversalmente enquanto o Nav2 tentava passar. Após
30 s, a meta não havia terminado e o teste a cancelou; o último comando foi
zero. A menor leitura frontal foi 0,364 m. Não foi feita medição de contatos,
logo o ensaio não demonstra passagem segura nem ausência de colisão. Também
houve avisos de atraso da árvore e timeout de solicitação de planejamento.
Naquele momento permaneciam pendentes os testes de passagem, espera,
recuperação, estações e margens; veja os ensaios posteriores abaixo.
Detalhes: `diagnosticos/nav2_20261208/tf02524/RESULTADOS.md`.

Em outro ensaio com o segundo carrinho móvel e a configuração inicial de
footprint `0,46 × 0,41 m`, o Gazebo registrou um contato entre o carrinho e a
roda direita. Foram então aumentados o footprint para `0,54 × 0,49 m` e a
inflação para `0,55 m`, e reduzida a velocidade máxima de comando para
`0,12 m/s`. A meta curta foi novamente alcançada, com distância real posterior
de 0,132 m. Com as margens maiores, as três tentativas com obstáculos móveis
foram canceladas pela margem preventiva do ensaio ou após 30 s, sem concluir
as metas. A captura de contatos da repetição não recebeu mensagens; assim, não
se comprovou ausência de contato nem passagem segura nessa repetição. Veja os
ensaios posteriores abaixo.

**Ensaios posteriores:** as oito metas (sete estações e HOME) foram concluídas
em sequência, com ruído ativo e obstáculos em suas posições estacionadas; o
maior erro de posição real medido foi 0,176 m. Os três tipos de obstáculos
cruzaram o trajeto em cenários controlados: as metas foram concluídas e os
monitores de contato não registraram colisões. Em outro cenário, dois carrinhos
bloquearam um corredor durante 10 s simulados e a meta foi concluída sem contato,
mas não foi demonstrada uma espera até a liberação: o robô continuou manobrando.
Uma meta fora do mapa foi abortada após recuperação, com comando final zero.
A injeção de um publicador concorrente bloqueou o comando ao controlador após
sua descoberta; a publicação concorrente em si não é impedida. Os ensaios não
substituem a missão completa com o gerenciador de obstáculos ativo. Dados e
limitações: `diagnosticos/nav2_20261208/verificacao_estacoes/RESULTADOS.md`.

```bash
ros2 action list | grep navigate
ros2 topic info /lidar_plugin/out -v
ros2 topic info /diff_drive_base_controller/cmd_vel_unstamped -v
```

Os obstáculos começam a se mover após o início da prova. Eles devem ser percebidos pelo LiDAR do robô; o próprio desafio diz que o tópico de estado dos obstáculos não deve substituir o sensor. [Fonte: README do desafio](https://github.com/davihdsantos/warehouse_task_challenge).

**Critério de conclusão:** o robô alcança todas as estações relevantes em testes individuais, mantém localização coerente e reage aos obstáculos móveis sem colisões observadas nos testes.

## 6. Implementar planejamento de tarefas e árvore de comportamentos

A árvore deve coordenar o avaliador e o Nav2. Uma estrutura inicial possível é:

```text
Missão
├── Inicializar e obter missão
├── Calcular e submeter plano inicial
└── Enquanto houver tarefas pendentes
    ├── Verificar eventos e bloqueios
    ├── Se houve mudança: cancelar objetivo afetado e replanejar
    ├── Selecionar próxima tarefa pronta
    ├── Informar navegação ao avaliador
    ├── Enviar objetivo da estação ao Nav2
    ├── Aguardar chegada validada pelo avaliador
    └── Solicitar conclusão e confirmar resultado
```

A ordem exata de envio dos comandos deve ser testada contra os eventos reais do avaliador. Uma chegada do Nav2, por si só, não substitui a validação `ARRIVED` do desafio.

### Checklist do protocolo

- [X] Criar cliente para `/challenge04/get_mission` e `/challenge04/get_task`.
- [X] Ler e interpretar os JSONs de missão, tarefas prontas e estações.
- [X] Publicar comandos JSON em `/challenge04/commands`.
- [X] Assinar `/challenge04/events` e `/challenge04/score`.
- [X] Observar o QoS `transient-local` de `/challenge04/mission`, caso esse tópico seja usado. A árvore assina o tópico com `transient-local` e consulta os serviços para obter o estado autoritativo.
- [X] Enviar `submit_plan` com todas as tarefas pendentes e precedências válidas.
- [X] Para cada tarefa, enviar `navigate` com a estação lógica.
- [X] Converter a estação em meta Nav2 no frame correto.
- [X] Aguardar a validação de chegada do avaliador.
- [X] Enviar `complete` com o identificador da tarefa e confirmar a conclusão.
- [X] Tratar falha de navegação, timeout, cancelamento e mensagens inválidas sem avançar falsamente a missão; testes de integração com avaliador real e Nav2 simulado.
- [X] Iniciar a prova apenas quando mapa, localização, Nav2 e planejador estiverem prontos.

### Ordenação das tarefas

A eficiência de sequência vale pontos. Como a missão tem poucas tarefas, uma solução direta é enumerar as ordens que respeitam as dependências e escolher a de menor distância euclidiana entre estações, começando pela pose atual do robô no momento da submissão. Essa é também a referência descrita pelo avaliador.

- [X] Construir o grafo de dependências.
- [X] Enumerar apenas ordens válidas.
- [X] Calcular o custo conforme o critério do desafio.
- [X] Submeter a melhor ordem e registrar a decisão.
- [X] Testar casos em que algumas tarefas já estejam concluídas.

**Validação:** um teste ROS com o avaliador real e Nav2/sensores simulados
completou T1 a T5; o avaliador aceitou a ordem `T1, T5, T3, T2, T4` com
razão de eficiência 1,0. Isso valida o protocolo inicial, mas não demonstra
uma missão física completa. Em Gazebo com Nav2 real e ruído, o plano foi aceito
(razão 0,996); o robô navegou para RACK_A, e o evento dinâmico ocorreu antes
que o Nav2 concluísse a meta. A árvore solicitou cancelamento e o Nav2 registrou
que cancelou e parou o robô, sem declarar T1 concluída. Os testes posteriores de falhas estão detalhados abaixo; a missão física
completa do desafio continua pendente.
Em ensaio físico adicional, com a mudança de tarefas adiada apenas para o
teste, o gerenciador de obstáculos continuou ativo desde STARTED. T1, T5 e T3
foram confirmadas; durante a navegação para PACK_A, houve contato do chassi com
o carrinho móvel 1. O monitor interrompeu a árvore e o Nav2 confirmou o
cancelamento. Portanto, a missão inicial física completa ainda não foi
validada, e a segurança com obstáculos móveis precisa ser corrigida e
retestada. Os nove cenários isolados de falha do protocolo passaram.
Detalhes: `diagnosticos/arvore_missao/RESULTADOS.md`.

**Critério de conclusão:** o sistema completa uma missão inicial de ponta a ponta, respeitando dependências e recebendo confirmação do avaliador em cada operação.

## 7. Implementar o replanejamento dinâmico

Esta etapa merece teste isolado: a mudança pode chegar quando o robô estiver parado, navegando ou perto de concluir uma entrega.

### Checklist

- [X] Detectar o evento de atualização e consultar novamente a missão.
- [X] Preservar tarefas já concluídas e atualizar destinos das pendentes.
- [X] Adicionar T6 e T7 ao plano, respeitando a dependência T6 → T7.
- [X] Cancelar uma meta ativa para `PACK_A` caso a estação tenha sido bloqueada.
- [X] Impedir novas navegações à estação bloqueada depois que a atualização for recebida e processada.
- [X] Recalcular a ordem das tarefas pendentes a partir da posição atual.
- [X] Enviar o novo `submit_plan`.
- [X] Enviar `replan_ack` após atualizar o plano.
- [X] Retomar a execução pela próxima tarefa válida.
- [X] Testar a mudança antes e depois da conclusão de T2 ou T4.
- [X] Testar mudança durante navegação para `PACK_A`.

**Validação:** nos seis cenários com avaliador real e Nav2 simulado, as sete
tarefas foram confirmadas e o avaliador aceitou o plano e o `replan_ack`. Foram
exercitadas mudanças antes e depois de T2, durante a navegação para PACK_A,
com aceite tardio da meta, durante uma confirmação de tarefa e após as cinco tarefas iniciais. A recusa de cancelamento foi testada separadamente: a árvore interrompe o replanejamento, sem presumir que o robô parou. Após o recebimento
da mudança não houve pedido de navegação para PACK_A; uma meta ativa foi
cancelada antes do novo plano. Os resultados não são uma prova de movimento
físico seguro. Como os eventos e comandos são assíncronos, não é possível
impedir um comando que já esteja em trânsito antes de a mudança ser conhecida.

Em Gazebo, com Nav2 real e evento normal de 45 s, a meta ativa foi cancelada,
o avaliador aceitou o novo plano e o `replan_ack`, e a próxima navegação foi
solicitada. O teste foi interrompido deliberadamente após a retomada, sem
contatos registrados nesse intervalo. A execução física completa permanece
pendente, inclusive pela colisão observada no ensaio anterior. Detalhes em
`diagnosticos/replanejamento_dinamico/RESULTADOS.md`.

**Critério de conclusão:** a missão continua após a mudança, sem visitar a estação bloqueada depois do evento, e o avaliador reconhece o plano atualizado.

## 8. Testar a pontuação e registrar evidências

A prova vale **30 pontos**, com os seguintes componentes:

| Critério | Pontos |
|---|---:|
| Plano inicial e dependências | 8 |
| Eficiência da sequência | 5 |
| Execução das operações | 8 |
| Replanejamento dinâmico | 6 |
| Eficiência temporal | 3 |

A parcela de tempo decai linearmente com o tempo decorrido; por isso, vale primeiro obter confiabilidade e depois otimizar a duração. [Fonte: critérios do desafio](https://github.com/davihdsantos/warehouse_task_challenge).

### Checklist de testes

- [X] Fazer uma execução de integração com obstáculos e evento dinâmico.
- [X] Repetir a prova com ruído de sensores e movimento habilitado.
- [X] Registrar início, eventos, tarefas concluídas, falhas, tempo e pontuação final.
- [X] Salvar logs ou rosbag dos tópicos relevantes.
- [ ] Repetir a execução em condições reproduzíveis para avaliar consistência. Uma repetição com a mesma configuração nominal foi feita, mas o gerador de ruído não foi reiniciado e o estado físico não foi reproduzido exatamente.
- [X] Testar recuperação após uma meta inacessível ou bloqueada. Ensaio isolado do Nav2 com meta fora do mapa: abortou após recuperações e parou; a retomada automática da missão não foi demonstrada.
- [X] Verificar que o reset do avaliador não é confundido com reset da posição do robô: o serviço não teletransporta o modelo.
- [ ] Gravar uma execução bem-sucedida mostrando a pontuação.

**Evidências:** a primeira execução física terminou com `FINISHED/COMPLETED`,
sete tarefas e 28,41 pontos. Na repetição, a árvore tratou o evento dinâmico e
confirmou T1 e T5, mas houve timeout de navegação para RACK_B; os monitores de
contato não registraram colisões. O rosbag da repetição tem 276,6 s e terminou
antes da falha, por motivo ainda não identificado; o log da missão contém a
falha. Não há vídeo de uma execução completa: a captura da janela RViz ficou
preta neste ambiente. Portanto os dois últimos itens de consistência e vídeo
permanecem pendentes. Detalhes e arquivos:
`diagnosticos/pontuacao_20261209/RESULTADOS.md`.

Na repetição, após o timeout da árvore, o avaliador permaneceu ativo até o
limite e publicou `FINISHED/TIME_LIMIT`, com 21,28/30 e duas tarefas concluídas.

O serviço `/challenge04/get_score` recalcula o tempo também depois de a prova
terminar, podendo retornar pontuação inferior à emitida no término. Use a
pontuação do evento `FINISHED` gravado durante a prova como resultado final.

Uma matriz mínima de acompanhamento:

| Execução | Ruído ativo | Evento tratado | Tarefas concluídas | Tempo | Pontos | Problema observado |
|---|---|---|---:|---:|---:|---|
| 1 | Sim, configuração capturada após a prova | Sim | 7/7 | 316,53 s | 28,41/30 final | Sem captura de contatos nessa execução |
| 2 | Sim, configuração capturada durante a prova | Sim | 2/7 | 346,2 s até término do processo | 21,28/30 final após limite de 600 s | Timeout ao navegar para RACK_B; sem contatos registrados |
| 3 | Pendente | Pendente | — | — | — | Necessária repetição controlada |

## 9. Preparar README, vídeo e apresentação

Os slides distribuem a nota entre **README 10%, apresentação 40% e pontuação na tarefa 50%**. A apresentação tem **15 minutos mais 5 minutos de perguntas**, todos os integrantes devem falar e a nota é individual.

### Checklist do README

- [X] Listar versões, dependências e instalação.
- [X] Descrever como compilar e executar, em ordem.
- [X] Explicar os parâmetros relevantes de ruído, mundo, mapa e localização.
- [X] Explicar o papel de cada prática anterior na tarefa final: modelo, controle, sensores, estimação, SLAM e navegação, conforme o que for efetivamente usado.
- [X] Explicar a árvore de comportamentos e o planejamento.
- [ ] Adicionar vídeo de uma execução de sucesso e sua pontuação.
- [X] Documentar principais problemas e soluções.
- [X] Descrever melhorias possíveis e como implementá-las.
- [ ] Informar a contribuição de cada integrante.
- [ ] Comentar o código nos pontos em que decisões e interfaces precisem de explicação.

### Checklist da apresentação

- [X] Dividir a fala entre todos os integrantes.
- [ ] Demonstrar a execução e comentar decisões de implementação.
- [ ] Mostrar mapa, localização, Nav2, sequência de tarefas e replanejamento.
- [ ] Mostrar a pontuação e explicar eventuais falhas.
- [ ] Ensaiar dentro dos 15 minutos.
- [ ] Preparar uma gravação como apoio e testar previamente o ambiente da sala.
- [X] Reservar tempo para perguntas e evitar atraso.

**Preparado:** o README foi atualizado com o papel das práticas, resultados,
limites e melhorias. Há dez slides em `apresentacao/index.html` e falas em
`APRESENTACAO_ROB_2026.md`, divididas entre Victoria e Maria Tereza, com
15 minutos previstos e mais 5 para perguntas. A divisão é um roteiro de
apresentação e não afirma contribuições individuais. A execução ao vivo, o
ensaio cronometrado, a verificação da sala, as contribuições de cada integrante
e o vídeo permanecem pendentes; o vídeo não foi produzido nesta etapa.

Encontrar e corrigir um bug do repositório do desafio por pull request pode render pontuação extra segundo os slides; trate isso como atividade adicional depois que a execução principal estiver estável.

## Ordem sugerida e marcos

| Ordem | Marco | Resultado esperado |
|---|---|---|
| 1 | Arena + robô | Avaliador identifica o modelo e sua pose |
| 2 | Sensores + TF | Dados coerentes com ruído documentado |
| 3 | Mapa + localização | Estações e robô alinhados no frame `map` |
| 4 | Nav2 | Metas individuais alcançadas com obstáculos |
| 5 | Planejamento + árvore | Missão inicial executada e validada |
| 6 | Replanejamento | Bloqueio e novas tarefas tratados |
| 7 | Ensaios | Execução repetível, pontuação e vídeo |
| 8 | Entrega | README completo e apresentação ensaiada |

A maior dependência técnica é a integração entre **coordenadas `world` das estações, localização em `map` e validação de chegada pela pose real**. Recomendo resolver e testar isso antes de investir no ajuste fino da árvore ou na otimização da pontuação.
