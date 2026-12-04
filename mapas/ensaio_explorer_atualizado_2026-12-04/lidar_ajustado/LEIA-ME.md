# Ensaio com explorador atualizado e LiDAR elevado — 04/12/2026

A simulação usou o mundo AWS e desafio nos commits registrados em
`dependencias.repos`, `sensor_noise:=true`, `motion_noise:=true`, URDF padrão
com LiDAR a 0,24 m de `base_link` e esfera de apoio com atrito padrão; a
variante experimental sem atrito não foi usada. O SLAM estava em mapeamento.

Mapa e grafo foram salvos com a física pausada após o ensaio. `mapa.yaml` e
`mapa.pgm` contêm a grade; `slam_parametros_ativos.yaml` é o dump da
configuração ativa e `grafo.posegraph`/`grafo.data` são o grafo serializado.
A retomada do grafo não foi testada. O mapa é parcial e não foi validado para
navegação ou alinhamento com o `world`.

Em monitoramento de 80 s, a menor distância observada a `RACK_B` foi 2,127 m
e a `AUDIT` foi 0,971 m; a tolerância de chegada do desafio é 0,65 m. O
explorador tentou um giro de recuperação e depois entrou em `HALTED` por espaço
insuficiente. Não há evidência de visita às estações ou fechamento de ciclo.
A pose real do Gazebo foi usada somente para auditoria, não para controle.

Antes da elevação, o LiDAR em mundo vazio e sem ruído reportou retornos laterais
em aproximadamente 0,125 m; após a elevação, esses retornos não apareceram em
nenhum dos dois setores laterais no mesmo cenário. A posição a 0,19 m no URDF
anterior era inferior ao topo das rodas (0,20 m); a nova posição é 0,24 m.
