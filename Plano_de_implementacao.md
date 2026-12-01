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

- [ ] Iniciar a arena do desafio e verificar se o mundo e os marcadores aparecem.
- [ ] Separar o bringup do robô em duas responsabilidades: iniciar o simulador e inserir/configurar o robô.
- [ ] Inserir o robô próximo de `HOME=(0,0)`, em espaço livre.
- [ ] Usar o mesmo nome de modelo no spawn e no argumento `robot_name` da arena. O launch atual usa `meu_robo`; o padrão da arena é `student_robot`.
- [ ] Garantir que haja apenas um `gzserver`, um robô e uma instância de cada controlador.
- [ ] Confirmar que `/gazebo/model_states` contém o nome correto do robô.
- [ ] Conferir visualmente os pontos das estações e sua acessibilidade.
- [ ] Confirmar que o plano horizontal do LiDAR intercepta a geometria dos obstáculos móveis.
- [ ] Documentar qualquer ajuste necessário às estações, explicando o motivo e preservando as regras do desafio.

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

- [ ] Confirmar o tipo e a taxa do LiDAR efetivamente publicado; o roteiro local indica `LaserScan` em `/lidar_plugin/out`.
- [ ] Verificar alcance, campo de visão e frame do LiDAR.
- [ ] Confirmar a publicação de odometria, IMU e `/clock`.
- [ ] Medir o comportamento do robô sob comandos repetidos e verificar a diferença entre movimento real e estimado.
- [ ] Identificar onde o ruído de movimento será aplicado e garantir que a configuração usada na avaliação mantém incerteza considerável.
- [ ] Conferir a cadeia TF: `map → odom → base_link → lidar_link`.
- [ ] Garantir um único publicador para cada transformação dinâmica, especialmente `odom → base_link`.
- [ ] Usar `use_sim_time:=true` nos nós que dependem do relógio da simulação.
- [ ] Guardar os parâmetros de ruído usados na execução final.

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

- [ ] Executar o robô no warehouse com LiDAR e odometria funcionando.
- [ ] Configurar o `slam_toolbox` para o tópico de `LaserScan` e os frames reais.
- [ ] Percorrer corredores e regiões das estações, fechando ciclos quando possível.
- [ ] Salvar o mapa e sua configuração.
- [ ] Conferir paredes, estantes, passagens e áreas livres no RViz.
- [ ] Verificar se o mapa cobre todas as estações necessárias.
- [ ] Registrar resolução, origem e versão do mundo usado para gerar o mapa.

### Checklist de localização

- [ ] Configurar `map_server` e uma solução de localização, por exemplo AMCL com o mapa salvo.
- [ ] Inicializar a pose do robô perto de `HOME`.
- [ ] Validar a sobreposição do LiDAR com o mapa em vários pontos do galpão.
- [ ] Confirmar que a localização continua coerente depois de curvas e percursos longos.
- [ ] Definir explicitamente a relação entre as coordenadas das estações no frame `world` e o frame `map`.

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

- [ ] Configurar `robot_base_frame`, frame global, tópico de odometria e tempo de simulação.
- [ ] Definir o `footprint` a partir das dimensões reais do robô, incluindo margem.
- [ ] Configurar a camada estática do costmap global e a camada de obstáculos.
- [ ] Configurar no costmap local o `LaserScan` correto, com marcação e limpeza de obstáculos.
- [ ] Ajustar inflação para manter distância das estantes sem fechar corredores transitáveis.
- [ ] Ajustar velocidades e acelerações para a base diferencial.
- [ ] Remapear a saída de velocidade do Nav2 para `/diff_drive_base_controller/cmd_vel_unstamped` e confirmar que o tipo de mensagem é compatível.
- [ ] Garantir que nenhum outro nó publique comandos de movimento durante a missão.
- [ ] Ajustar tolerâncias de chegada: a posição real precisa ficar dentro da tolerância do avaliador, cujo padrão é **0,65 m**; usar uma meta de navegação mais restrita, com margem para erro de localização.
- [ ] Testar navegação para cada estação individualmente, com ruído.
- [ ] Testar passagem e espera diante dos três obstáculos móveis sem usar o tópico de diagnóstico deles como sensor.
- [ ] Testar cancelamento de meta, recuperação e parada segura quando uma rota falhar.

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

- [ ] Criar cliente para `/challenge04/get_mission` e `/challenge04/get_task`.
- [ ] Ler e interpretar os JSONs de missão, tarefas prontas e estações.
- [ ] Publicar comandos JSON em `/challenge04/commands`.
- [ ] Assinar `/challenge04/events` e `/challenge04/score`.
- [ ] Observar o QoS `transient-local` de `/challenge04/mission`, caso esse tópico seja usado.
- [ ] Enviar `submit_plan` com todas as tarefas pendentes e precedências válidas.
- [ ] Para cada tarefa, enviar `navigate` com a estação lógica.
- [ ] Converter a estação em meta Nav2 no frame correto.
- [ ] Aguardar a validação de chegada do avaliador.
- [ ] Enviar `complete` com o identificador da tarefa e confirmar a conclusão.
- [ ] Tratar falha de navegação, timeout, cancelamento e mensagens inválidas sem avançar falsamente a missão.
- [ ] Iniciar a prova apenas quando mapa, localização, Nav2 e planejador estiverem prontos.

### Ordenação das tarefas

A eficiência de sequência vale pontos. Como a missão tem poucas tarefas, uma solução direta é enumerar as ordens que respeitam as dependências e escolher a de menor distância euclidiana entre estações, começando pela pose atual do robô no momento da submissão. Essa é também a referência descrita pelo avaliador.

- [ ] Construir o grafo de dependências.
- [ ] Enumerar apenas ordens válidas.
- [ ] Calcular o custo conforme o critério do desafio.
- [ ] Submeter a melhor ordem e registrar a decisão.
- [ ] Testar casos em que algumas tarefas já estejam concluídas.

**Critério de conclusão:** o sistema completa uma missão inicial de ponta a ponta, respeitando dependências e recebendo confirmação do avaliador em cada operação.

## 7. Implementar o replanejamento dinâmico

Esta etapa merece teste isolado: a mudança pode chegar quando o robô estiver parado, navegando ou perto de concluir uma entrega.

### Checklist

- [ ] Detectar o evento de atualização e consultar novamente a missão.
- [ ] Preservar tarefas já concluídas e atualizar destinos das pendentes.
- [ ] Adicionar T6 e T7 ao plano, respeitando a dependência T6 → T7.
- [ ] Cancelar uma meta ativa para `PACK_A` caso a estação tenha sido bloqueada.
- [ ] Garantir que nenhuma nova navegação seja solicitada para a estação bloqueada.
- [ ] Recalcular a ordem das tarefas pendentes a partir da posição atual.
- [ ] Enviar o novo `submit_plan`.
- [ ] Enviar `replan_ack` após atualizar o plano.
- [ ] Retomar a execução pela próxima tarefa válida.
- [ ] Testar a mudança antes e depois da conclusão de T2 ou T4.
- [ ] Testar mudança durante navegação para `PACK_A`.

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

- [ ] Fazer uma execução de integração com obstáculos e evento dinâmico.
- [ ] Repetir a prova com ruído de sensores e movimento habilitado.
- [ ] Registrar início, eventos, tarefas concluídas, falhas, tempo e pontuação final.
- [ ] Salvar logs ou rosbag dos tópicos relevantes.
- [ ] Repetir a execução nas mesmas condições para avaliar consistência.
- [ ] Testar recuperação após uma meta inacessível ou bloqueada.
- [ ] Verificar que o reset do avaliador não é confundido com reset da posição do robô: o serviço não teletransporta o modelo.
- [ ] Gravar uma execução bem-sucedida mostrando a pontuação.

Uma matriz mínima de acompanhamento:

| Execução | Ruído ativo | Evento tratado | Tarefas concluídas | Tempo | Pontos | Problema observado |
|---|---|---|---:|---:|---:|---|
| 1 |  |  |  |  |  |  |
| 2 |  |  |  |  |  |  |
| 3 |  |  |  |  |  |  |

## 9. Preparar README, vídeo e apresentação

Os slides distribuem a nota entre **README 10%, apresentação 40% e pontuação na tarefa 50%**. A apresentação tem **15 minutos mais 5 minutos de perguntas**, todos os integrantes devem falar e a nota é individual.

### Checklist do README

- [ ] Listar versões, dependências e instalação.
- [ ] Descrever como compilar e executar, em ordem.
- [ ] Explicar os parâmetros relevantes de ruído, mundo, mapa e localização.
- [ ] Explicar o papel de cada prática anterior na tarefa final: modelo, controle, sensores, estimação, SLAM e navegação, conforme o que for efetivamente usado.
- [ ] Explicar a árvore de comportamentos e o planejamento.
- [ ] Adicionar vídeo de uma execução de sucesso e sua pontuação.
- [ ] Documentar principais problemas e soluções.
- [ ] Descrever melhorias possíveis e como implementá-las.
- [ ] Informar a contribuição de cada integrante.
- [ ] Comentar o código nos pontos em que decisões e interfaces precisem de explicação.

### Checklist da apresentação

- [ ] Dividir a fala entre todos os integrantes.
- [ ] Demonstrar a execução e comentar decisões de implementação.
- [ ] Mostrar mapa, localização, Nav2, sequência de tarefas e replanejamento.
- [ ] Mostrar a pontuação e explicar eventuais falhas.
- [ ] Ensaiar dentro dos 15 minutos.
- [ ] Preparar uma gravação como apoio e testar previamente o ambiente da sala.
- [ ] Reservar tempo para perguntas e evitar atraso.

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
