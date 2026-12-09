# Replanejamento dinâmico: evidências

## Avaliador real e Nav2 simulado

`teste_replanejamento.py` executa o avaliador do desafio em domínio isolado,
com pose, mapa, relógio, LiDAR e servidor Nav2 simulados. A mudança foi
injetada em seis momentos: antes de T2; depois de T2 e antes de T4; durante
navegação para PACK_A; enquanto essa meta aguardava aceite; enquanto uma
conclusão aguardava resposta; e após as cinco
tarefas iniciais. Em cada execução o avaliador confirmou as sete tarefas,
aceitou o plano dinâmico com T6 antes de T7, reconheceu `replan_ack` e não
registrou tentativa de navegar à estação bloqueada. Nas mudanças durante a
meta para PACK_A e antes do aceite, o servidor de ação confirmou cancelamento.
Um teste adicional fez o servidor recusar o cancelamento: a árvore falhou e
não submeteu outro plano nem enviou reconhecimento. A recusa não garante que
o robô tenha parado; a navegação deve ser interrompida e verificada. Os
arquivos de log correspondentes contêm os comandos, eventos e pontuação.
O tempo e a pontuação dessas simulações usam movimento instantâneo e não são
representativos da prova física.

## Gazebo e Nav2 reais

O teste `ensaio_gazebo.log` usou mapa, AMCL, LiDAR, Nav2 e ruído com o evento
normal de 45 s. A meta para RACK_A foi cancelada, o avaliador aceitou o plano
atualizado e reconheceu `replan_ack`, e a árvore pediu novamente navegação para
RACK_A. Em seguida o supervisor interrompeu o ensaio deliberadamente. Os dois
monitores de contatos não registraram contato durante o intervalo; o resultado
não comprova que todas as tarefas físicas seriam concluídas sem colisões.
`ensaio_gazebo_resultado.json` guarda o resultado do supervisor.

Durante outro ensaio físico anterior, houve contato com o carrinho 1 antes de
completar a missão inicial; ver `../arvore_missao/RESULTADOS.md`. A reação a
obstáculos e a missão física completa continuam pendentes. Eventos e comandos
via ROS são assíncronos; a árvore bloqueia novas metas para PACK_A depois que
recebe a atualização, mas não pode impedir um comando já em trânsito antes
dela ser recebida.
