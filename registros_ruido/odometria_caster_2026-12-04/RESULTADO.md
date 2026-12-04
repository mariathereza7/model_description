# Nova verificação da odometria com esfera sem atrito — 04/12/2026

A variante experimental `registros_ruido/investigacao_contato_2026-12-02/caster_sem_atrito.urdf`
foi usada em mundo livre, com `sensor_noise:=false` e `motion_noise:=false`.
Os URDFs de produção não declaram `mu1=0` nem `mu2=0` para a esfera; portanto,
esta medição não representa automaticamente o robô iniciado por `inserir_robo.sh`.
A variante altera o atrito da esfera fixa de apoio, não o das rodas motrizes.

Foram feitos três avanços sequenciais no mesmo mundo plano, de 0,2 m/s por 3 s
simulados, seguidos de parada. As distâncias são deslocamentos entre início e
fim, cada uma no seu frame relativo:

| Ensaio | Real (Gazebo) | Odometria | Arco das rodas |
|---|---:|---:|---:|
| 1 | 0,6058 m | 0,5960 m | 0,5960 m |
| 2 | 0,5896 m | 0,5800 m | 0,5800 m |
| 3 | 0,6099 m | 0,6000 m | 0,6000 m |

Médias: 0,6018 m reais e 0,5920 m na odometria; diferença média de −0,0098 m
(aproximadamente −1,6% da distância real). O arco das rodas coincidiu com a
odometria. São três segmentos sequenciais de um mesmo teste, não reinicializações
independentes. Ainda não foram testadas curvas, obstáculos, ruído ou warehouse.
