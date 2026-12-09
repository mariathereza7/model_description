# Apresentação — robô logístico no galpão

**Integrantes:** Victoria e Maria Tereza  
**Duração:** 15 minutos de apresentação, seguidos de 5 minutos de perguntas.  
**Divisão sugerida:** 10 slides de até 1 minuto e 30 segundos; Victoria apresenta
os slides 1, 3, 5, 7 e 9, e Maria Tereza os slides 2, 4, 6, 8 e 10. Cada uma
fica responsável por aproximadamente 7 minutos e 30 segundos. A distribuição
é uma sugestão de fala, não uma declaração sobre quem implementou cada parte.

O texto de cada slide pode ser usado para preparar slides visuais; as falas são
um roteiro para adaptar e ensaiar. A demonstração começa durante a apresentação
e continua em paralelo: não há garantia de que termine dentro de 15 minutos.
Os resultados históricos devem ser identificados como tais, sem afirmar que a
execução em andamento obteve a mesma pontuação.

## Antes da apresentação — fora dos 15 minutos

- Conferir se o ambiente da sala suporta Gazebo, RViz, projetor e os scripts.
- Compilar conforme o README e iniciar arena, robô, localização e Nav2. Deixar
  o RViz aberto com mapa, robô, LiDAR e marcadores de estação visíveis.
- Definir a pose inicial somente após confirmar que o robô está em HOME. Se a
  prova anterior tiver terminado, o reset do avaliador não reposiciona o robô.
- Preparar em uma aba o [resultado final registrado](diagnosticos/pontuacao_20261209/execucao_1/pontuacao_final.json)
  de 28,41 pontos e em outra o [resultado da repetição](diagnosticos/pontuacao_20261209/execucao_2/pontuacao_final.json)
  de 21,28 pontos. Não confundir a consulta tardia ao serviço com o evento
  final: o serviço pode recalcular o tempo após a prova acabar.
- Deixar aberto um terminal para iniciar `./executar_tarefa.sh` quando o slide 2
  começar, desde que a arena esteja pronta e o avaliador esteja aguardando.
  A ordem completa está em [README — execução](src/model_description/README.md).
- Como não há vídeo completo válido, não prometer vídeo de apoio. Se a
  demonstração falhar, usar os logs e resultados salvos, identificando-os como
  registros históricos, e explicar o que aconteceu.

## Slide 1 — Objetivo do desafio

**Tempo:** 0:00–1:30  
**Responsável:** Victoria

**No slide**

- Transporte, entrega e inspeção em um galpão simulado.
- Tarefas com precedências, obstáculos móveis e mudança durante a prova.
- Objetivo: executar a missão com incerteza de sensores e movimento.

**Fala sugerida**

> Nosso objetivo foi integrar um robô móvel diferencial a uma missão logística
> em um galpão simulado. O avaliador apresenta tarefas de coleta, entrega e
> inspeção em estações específicas. Algumas tarefas dependem de outras: por
> exemplo, precisamos coletar um item antes de entregá-lo.
>
> Além de planejar a sequência, o robô precisa navegar com incerteza e lidar
> com obstáculos móveis. A missão também muda durante a execução: uma estação
> é bloqueada e novas tarefas são adicionadas. Vamos apresentar como
> integramos o robô, a localização, o Nav2 e a árvore de comportamentos, e
> mostrar tanto os resultados obtidos quanto as limitações encontradas.

**Visual:** imagem ou esquema do galpão com HOME, estantes, áreas de entrega e
um carrinho móvel.

## Slide 2 — Arquitetura e início da demonstração

**Tempo:** 1:30–3:00  
**Responsável:** Maria Tereza

**No slide**

```text
LiDAR + odometria → mapa salvo + AMCL → Nav2 → perturbação → controlador
                            ↑             ↑
                    mapa / TF       árvore ↔ avaliador
```

**Fala sugerida**

> A arquitetura tem três responsabilidades principais. A primeira é localizar
> o robô usando o mapa, o LiDAR e a odometria. A segunda é executar uma meta de
> navegação com o Nav2. A terceira é coordenar as tarefas com o avaliador por
> meio da nossa árvore de comportamentos.
>
> O avaliador fornece os nomes das estações e as tarefas. A árvore escolhe a
> ordem e envia metas ao Nav2. O comando de velocidade passa por um nó que
> adiciona perturbação antes de chegar ao controlador diferencial. Com a arena,
> o robô, a localização e o Nav2 já preparados, vamos iniciar a missão agora.

**Ação:** executar `./executar_tarefa.sh`; mostrar o plano aceito no terminal e
manter o RViz visível. Se não iniciar, relatar a falha e seguir com as evidências.

## Slide 3 — Robô, sensores e incerteza

**Tempo:** 3:00–4:30  
**Responsável:** Victoria

**No slide**

- Robô diferencial; odometria do controlador de rodas.
- LiDAR 2D: `/lidar_plugin/out`, tipo `LaserScan`.
- Perturbação física nos comandos: ganhos linear e angular e desvio angular.

**Fala sugerida**

> O robô é uma base diferencial descrita em URDF. O controlador recebe
> velocidades linear e angular e publica a odometria usada pela cadeia de
> transformações. O LiDAR fornece um `LaserScan` no tópico mostrado no slide,
> utilizado tanto no mapeamento quanto na navegação.
>
> Para representar incerteza de movimento, o comando do Nav2 passa pelo nó de
> perturbação antes de chegar ao controlador. No perfil capturado, os desvios
> configurados para os ganhos linear e angular e para o desvio angular por
> avanço foram 0,20. A descrição do robô também contém parâmetros de ruído nos
> sensores. Esses valores foram registrados, mas a aplicação estatística de
> cada ruído de sensor pelo Gazebo ainda precisa ser verificada.

**Visual:** cadeia `/cmd_vel → motion_noise_node → controlador`, com LiDAR e
rodas identificados.

## Slide 4 — Mapa e localização

**Tempo:** 4:30–6:00  
**Responsável:** Maria Tereza

**No slide**

- `slam_toolbox` para construir o mapa salvo; `map_server` e AMCL na missão.
- TF: `map → odom → base_link → lidar_link`.
- Mapa de 0,05 m/pixel, ainda parcial.

**Fala sugerida**

> Usamos o `slam_toolbox` na etapa de construção do mapa. Depois salvamos uma
> grade de ocupação e, na missão, utilizamos o `map_server` para publicá-la e o
> AMCL para localizar o robô. O SLAM e o AMCL não são iniciados juntos nessa
> sequência de execução.
>
> A cadeia de TF permite relacionar o mapa à odometria, à base e ao LiDAR.
> Existe ainda uma diferença importante de coordenadas: as estações do desafio
> são dadas em `world`, enquanto o Nav2 trabalha em `map`. Usamos uma
> transformação calibrada para converter as posições e também para exibir os
> marcadores no RViz.
>
> O mapa tem resolução de cinco centímetros por pixel, mas ainda é parcial;
> não afirmamos cobertura completa nem fechamento de ciclo comprovado.

**Ação:** apontar no RViz o mapa, o robô, os pontos do LiDAR e os marcadores.

## Slide 5 — Navegação e obstáculos

**Tempo:** 6:00–7:30  
**Responsável:** Victoria

**No slide**

- Nav2: planejamento global, controle local e costmaps.
- Footprint `0,54 × 0,49 m`; inflação `0,55 m`.
- Comando linear máximo `0,12 m/s`; tolerância de posição `0,20 m`.

**Fala sugerida**

> O Nav2 recebe a meta no frame do mapa, calcula uma rota e acompanha o
> trajeto. Os costmaps combinam o mapa salvo com obstáculos observados pelo
> LiDAR. Definimos um footprint com margem sobre as dimensões do robô e uma
> camada de inflação para manter distância das estruturas.
>
> Reduzimos a velocidade máxima de comando e usamos uma tolerância de chegada
> mais restrita que os 0,65 metro aceitos pelo avaliador. A perturbação pode
> alterar a velocidade efetiva, então o limite citado é do comando, não uma
> garantia sobre a velocidade física.
>
> Houve testes de passagem com obstáculos, mas também um contato com um
> carrinho em outro ensaio. Por isso não podemos afirmar que a navegação é
> segura em todas as situações.

**Visual:** footprint, costmap local e um exemplo de obstáculo observado.

## Slide 6 — Planejamento e protocolo da missão

**Tempo:** 7:30–9:00  
**Responsável:** Maria Tereza

**No slide**

1. Consultar missão e tarefas prontas.
2. Enumerar ordens que respeitam as dependências e minimizar distância.
3. Enviar plano, navegar, aguardar `ARRIVED` e confirmar `complete`.

**Fala sugerida**

> Para escolher a sequência, construímos as dependências entre tarefas e
> enumeramos apenas ordens válidas. Para cada ordem, calculamos a distância
> euclidiana entre as estações a partir da pose estimada atual e escolhemos a
> de menor custo, seguindo o critério do avaliador.
>
> A árvore envia o plano completo e espera sua aceitação. Em cada tarefa,
> informa a estação ao avaliador, converte a posição para o mapa e envia a meta
> ao Nav2. Um sucesso do Nav2 sozinho não conclui a operação: a árvore também
> espera o evento `ARRIVED` do avaliador. Só então solicita `complete` e
> aguarda `TASK_COMPLETED` antes de avançar.

**Visual:** fluxograma de uma tarefa, mostrando as duas confirmações de chegada.

## Slide 7 — Mudança dinâmica

**Tempo:** 9:00–10:30  
**Responsável:** Victoria

**No slide**

- Após 45 s: bloqueio de PACK_A e atualização das tarefas pendentes.
- Inclusão de T6 e T7, com precedência T6 → T7.
- Cancelar meta → consultar missão → submeter plano → `replan_ack`.

**Fala sugerida**

> Durante a prova ocorre uma mudança dinâmica. O avaliador bloqueia PACK_A,
> redireciona entregas pendentes e adiciona as tarefas T6 e T7, mantendo a
> dependência entre elas.
>
> Quando a árvore recebe a atualização, ela cancela a meta ativa e espera seu
> término. Depois consulta novamente a missão, preserva o que já foi
> concluído, calcula a ordem das tarefas restantes e submete o novo plano. Só
> após a aceitação envia o reconhecimento de replanejamento e retoma.
>
> Testamos cenários com a mudança antes e depois de uma entrega, durante uma
> meta para PACK_A e enquanto uma meta aguardava aceite. Se o cancelamento for
> recusado, a árvore não deve avançar como se o robô estivesse parado.

**Ação:** se o evento já tiver ocorrido na demonstração, apontar
`DYNAMIC_CHANGE`, `PLAN_ACCEPTED` e `REPLAN_ACKNOWLEDGED` no terminal.

## Slide 8 — Demonstração e interpretação

**Tempo:** 10:30–12:00  
**Responsável:** Maria Tereza

**No slide**

- RViz: mapa, robô, LiDAR e estações.
- Terminal: tarefa atual, eventos e reconhecimento do avaliador.
- Resultado ao vivo somente após `FINISHED`.

**Fala sugerida**

> Na demonstração, o RViz nos ajuda a acompanhar a pose estimada, o mapa e os
> retornos do LiDAR. Os marcadores mostrados no mapa foram convertidos das
> coordenadas do mundo para o mesmo frame usado pelo Nav2.
>
> No terminal, podemos acompanhar as solicitações de navegação, as chegadas
> reconhecidas e as tarefas concluídas. Após a mudança dinâmica, esperamos ver
> o plano atualizado e o reconhecimento do avaliador. Como a demonstração
> continua durante a fala e pode sofrer atrasos ou falhas, só podemos dizer
> que ela terminou quando aparecer `FINISHED` com o resultado daquela própria
> execução.

**Ação:** mostrar um evento real em andamento. Se houver falha, mostrar a
mensagem, interromper com segurança se necessário e continuar com os logs salvos.

## Slide 9 — Resultados e pontuação

**Tempo:** 12:00–13:30  
**Responsável:** Victoria

**No slide**

| Ensaio | Tarefas | Tempo | Pontuação | Resultado |
|---|---:|---:|---:|---|
| 1 | 7/7 | 316,53 s | 28,41/30 | Concluído; sem monitor de contato |
| 2 | 2/7 | 600 s | 21,28/30 | Timeout em RACK_B |

**Fala sugerida**

> Em uma execução física no Gazebo, o avaliador confirmou as sete tarefas em
> 316,53 segundos, com 28,41 de 30 pontos. O plano e o replanejamento foram
> aceitos. Como não havia monitor de contato nessa execução, a pontuação não
> comprova ausência de colisões.
>
> Em uma segunda tentativa, com a mesma configuração nominal de ruído, duas
> tarefas foram concluídas. A navegação para RACK_B atingiu o timeout; depois,
> o avaliador encerrou a prova pelo limite de tempo com 21,28 pontos. Os
> monitores não registraram contato até a árvore parar. As condições não eram
> exatamente idênticas, pois o gerador aleatório continuou em execução e o
> estado físico foi reinicializado separadamente.

**Ação:** mostrar os arquivos dos dois eventos `FINISHED` salvos. Não atribuir
esses resultados à execução ao vivo.

## Slide 10 — Dificuldades, melhorias e encerramento

**Tempo:** 13:30–15:00  
**Responsável:** Maria Tereza

**No slide**

- Mapa parcial e atrasos observados no SLAM/TF.
- Contato com carrinho e timeout em RACK_B em ensaios distintos.
- Melhorar cobertura, reação a obstáculos e repetibilidade.

**Fala sugerida**

> As principais dificuldades foram obter um mapa completo e uma localização
> consistente, manter o SLAM atualizado e lidar com os obstáculos móveis.
> Também observamos um contato com um carrinho em um ensaio e um timeout em
> RACK_B na repetição da missão. São ocorrências diferentes; ainda precisamos
> investigar suas causas antes de afirmar uma correção.
>
> Como próximos passos, completaríamos e validaríamos o mapa, compararíamos
> scans com a grade em cada estação e repetiríamos cenários de obstáculos com
> medições de distância e contato. Também investigaríamos o timeout e
> reiniciaríamos os nós e a semente de ruído para uma comparação mais
> controlada. Por fim, falta gravar uma execução completa bem-sucedida com a
> pontuação. Obrigada; estamos prontas para as perguntas.

## Perguntas prováveis — 15:00–20:00

As duas podem responder, alternando conforme o assunto e deixando a outra
complementar. Essas respostas são sugestões; adaptem ao que foi efetivamente
feito por cada integrante.

1. **Por que o Nav2 usa `map` se o avaliador fornece `world`?**  
   Porque a localização e o mapa salvo estão em `map`; aplicamos uma
   calibração `world → map` para as metas e marcadores. A calibração depende do
   mapa e precisa ser revista se ele mudar.
2. **Como garantem que uma tarefa foi concluída?**  
   A árvore espera sucesso do Nav2 e `ARRIVED`, envia `complete` e só avança
   após `TASK_COMPLETED` ou confirmação coerente de término do avaliador.
3. **O que acontece quando PACK_A é bloqueada?**  
   A árvore processa a atualização, cancela a meta ativa, consulta tarefas
   atualizadas, envia o plano e aguarda `replan_ack`. Eventos e comandos são
   assíncronos; um comando anterior à recepção da mudança pode estar em trânsito.
4. **A pontuação de 28,41 prova ausência de colisão?**  
   Não. Não havia monitor de contato naquela execução; outra tentativa
   registrou contato com um carrinho.
5. **O mapa está completo e a localização é robusta?**  
   Não foi demonstrado. O mapa é parcial e houve perda de localização em uma
   sessão anterior; ensaios adicionais são necessários.
6. **Por que a repetição falhou?**  
   A navegação para RACK_B atingiu timeout e houve avisos de atraso no
   planejamento. A causa exata ainda não foi determinada; não devemos atribuí-la
   ao ruído sem uma comparação controlada.
7. **Como foi aplicado o ruído?**  
   O nó de movimento perturba os comandos antes do controlador. O URDF contém
   ruído de sensores, mas a aplicação estatística desses parâmetros no Gazebo
   ainda precisa ser confirmada.

## Checklist de preparação para as integrantes

- [ ] Conferir o texto e substituir detalhes que não correspondam ao trabalho realizado.
- [ ] Preencher no README as contribuições reais de Victoria e Maria Tereza.
- [ ] Preparar os slides visuais a partir deste roteiro, se forem usados.
- [ ] Verificar o projetor e o ambiente da sala, e ensaiar com cronômetro.
- [ ] Definir quem responde primeiro a cada pergunta técnica.
- [ ] Gravar e testar vídeo de uma execução completa, se for produzido antes da entrega.
