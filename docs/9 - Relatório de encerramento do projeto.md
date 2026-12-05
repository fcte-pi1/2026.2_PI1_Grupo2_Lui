# Relatório de encerramento do projeto

## Resumo executivo

O projeto desenvolveu um protótipo de robô Micromouse para navegação autônoma em labirintos, acompanhado de uma plataforma web de monitoramento. A solução reúne estrutura mecânica, alimentação por bateria recarregável, eletrônica embarcada, controle de movimento e software de mapeamento e comunicação. O robô utiliza as leituras de paredes e a estimativa de deslocamento para atualizar o mapa e decidir a próxima ação em direção ao canto diagonalmente oposto à partida.

O desenvolvimento foi conduzido por 19 integrantes, distribuídos entre Estruturas, Energia, Eletrônica e Software, com coordenação geral e gerências de área. O trabalho compreendeu definição de requisitos, elaboração da EAP, planejamento de custos e prazos, projetos conceituais, construção do protótipo e da pista, implementação do sistema e campanhas de testes. As entregas estão organizadas no repositório, com issues, código, desenhos, relatórios, imagens e links para vídeos.

| Área | Entregas consolidadas |
|---|---|
| Estruturas | Projeto do chassi, suportes e encaixes; elementos de locomoção; construção da pista; verificação dimensional, de estabilidade e de resistência. |
| Energia | Dimensionamento da alimentação; bateria recarregável de 7,4 V e 3300 mAh; distribuição e regulação de tensão; ensaios de operação dos motores e análise do comportamento da bateria. |
| Eletrônica | Integração da ESP32, ponte H DRV8833, motores N20 com encoders, três sensores HC-SR04, IMU MPU6500 e monitor INA226; montagem e diagnósticos dos componentes. |
| Software | Firmware em C++/Arduino com PlatformIO; mapeamento e busca Flood Fill/BFS; controle de movimento; comunicação Bluetooth; backend e frontend em TypeScript; testes automatizados e armazenamento dos mapas de tentativas no navegador. |
| Integração | Ajustes de montagem, calibração, avanço, frenagem, curvas e correção de rumo; telemetria e comandos de início/parada pelo painel; locomoção alimentada pela bateria, sem dependência do cabo USB para tração. |

A equipe informou o atendimento dos critérios de aceite e a conclusão física dos três percursos apresentados para a etapa final: os dois labirintos 4×4 foram resolvidos na primeira tentativa, e o labirinto 8×4, na terceira. O resultado consolida a capacidade de navegação do protótipo e evidencia a importância da qualidade das leituras dos sensores para a repetibilidade do percurso.

## Discussão de resultados

### Planejado x realizado

| **Item** | **Planejado** | **Realizado** |
|:---|---|---|
| Objetivos | Construir um Micromouse autônomo, capaz de mapear labirintos, navegar até o canto oposto e transmitir telemetria para um sistema web. O TAP estabeleceu metas de tempo e desempenho na avaliação. | Protótipo construído e instrumentado, com mapeamento, decisão de rota, controle de tração e painel integrados. Segundo os resultados finais informados pela equipe, os dois percursos 4×4 foram concluídos na primeira tentativa, e o 8×4, na terceira. |
| Prazos | Executar as fases de iniciação, planejamento, desenvolvimento e encerramento, com entrega final prevista até 04/12/2026. | Documentação, construção e implementação foram desenvolvidas ao longo das fases; a avaliação da equipe e este encerramento foram consolidados em 03/12/2026. O cronograma mantém percentuais administrativos desatualizados e não permite calcular, sozinho, os desvios de prazo das entregas. |
| Orçamento | Definir os componentes, serviços e recursos de fabricação, incluindo uma referência econômica para o tempo dos estudantes. | Os itens originais foram adquiridos e utilizados pelos valores previstos. O desembolso final informado foi de R$ 779,91, frente a R$ 676,91 previstos. O acréscimo de R$ 103,00 decorreu da placa perfurada, de duas reimpressões e da reposição de um regulador buck. |
| Escopo | Atender ao conjunto de funcionalidades definido no MVP e disponibilizar configuração para labirintos 4×4, 8×4 e 12×4. | O software oferece os três formatos e calcula automaticamente o destino no canto oposto. Os três percursos físicos informados para o fechamento foram dois 4×4 e um 8×4, todos concluídos. O formato 12×4 permanece disponível no software, sem resultado físico final informado nesta consolidação. |
| Integração e validação | Verificar os subsistemas individualmente e depois avaliar o funcionamento conjunto do robô e do painel. | Produzidos relatórios de estruturas, energia, hardware, software e integração, com ensaios físicos, testes automatizados e evidências audiovisuais. As campanhas orientaram correções de montagem, alimentação dos sensores, calibração e navegação. |
| Gestão e equipe | Distribuir as entregas entre as quatro áreas e coordenar as interfaces por meio do GitHub. | Requisitos, EAP, cronograma, issues e registros de integração organizaram o trabalho. Na [avaliação de desempenho da equipe](<8 - Avaliação de desempenho.md>), foram registradas as avaliações individuais dos 19 integrantes, conforme as notas informadas pela equipe para os critérios do modelo. |

O [TAP](<1 - TAP.md>), a [definição do MVP](<2 - Requisitos/MVP.md>) e o [cronograma](<5 - Cronograma.md>) registram o planejamento. As datas planejadas e os estados de issues devem ser conciliados com as entregas efetivas, sem interpretar percentuais antigos como comprovação de atraso ou ausência de trabalho.

### Resultados técnicos e evidências

| Subsistema ou ensaio | Resultado registrado | Contexto da avaliação |
|---|---|---|
| Estrutura e dimensões | Massa de 339 g e diagonais de 155 mm e 155,7 mm na montagem ensaiada. | Resultados da campanha de verificação dimensional e estrutural, dentro das referências adotadas no relatório. Não representam uma nova medição após alterações posteriores da montagem. |
| Estabilidade | Ângulo médio de tombamento estático de 20,7°. | Ensaio estático com três repetições; complementa as observações de locomoção, sem substituir avaliação dinâmica no percurso. |
| Alimentação | Em 15 minutos de operação dos motores, a bateria passou de 7,80 V para 7,66 V; a saída do regulador permaneceu em 5,93 V. | Ensaio de bancada dos motores, sem a ESP32. Permitiu avaliar a alimentação nessa condição; não constitui medição da autonomia completa do robô nem validação de todos os transientes durante a navegação. |
| Controle de movimento | Avanços de uma célula, frenagem e giros de 30°, 90° e 180° foram exercitados; um ensaio com alvo de 90° terminou em 89,61° pela IMU. | Ajustes supervisionados de distância, sincronização das rodas e rumo; o resultado angular se refere ao ensaio específico. |
| Sensores de parede | Troca da fiação e mudança da alimentação dos HC-SR04 de 3,3 V para 5 V, com correção do problema informada pela equipe. | A revisão elétrica foi acompanhada de calibração, filtragem e comparação das leituras, melhorando a base usada para reconhecer paredes. |
| Comunicação e painel | Recepção Bluetooth real, apresentação do mapa e de métricas, confirmação de comandos de início/parada e acompanhamento da bateria. | O diagnóstico parado registrou 115 quadros válidos em três conexões. Ensaios posteriores de movimento apresentaram quedas de comunicação, tratadas nas questões em aberto. |
| Software e dados | Implementação de testes unitários, de integração e E2E, além de mapas de tentativas armazenados no navegador. | Testes nativos e cenários controlados permitiram verificar módulos sem depender da montagem física. A arquitetura de histórico em banco e o armazenamento local do navegador são entregas distintas. |

Os resultados detalhados estão nos relatórios de [Estruturas](<7.1 - Testes de estrutura.md>), [Energia](<7.2 - Testes de energia.md>), [Hardware](<7.3 - Testes de hardware/7.3 - Testes de hardware.md>), [Software](<7.4 - Testes de software.md>) e [Integração](<7.5 - Testes de integração.md>). Os vídeos vinculados ao relatório de integração complementam as tabelas com a observação das manobras e da locomoção sem cabo.

### Síntese da navegação e da plataforma

A versão de encerramento utiliza Flood Fill para decidir o próximo deslocamento a partir do mapa, recalculando a rota quando novas paredes são observadas. A partida é configurável, e a chegada corresponde ao canto diagonalmente oposto.

Os resultados físicos finais pela equipe em 03/12/2026:

| Percurso | Resultado | Tentativa em que concluiu | Observação |
|---|---|---:|---|
| Primeiro labirinto 4×4 | Concluído | 1ª | Percurso resolvido na primeira tentativa. |
| Segundo labirinto 4×4 | Concluído | 1ª | Percurso resolvido na primeira tentativa. |
| Labirinto retangular 8×4 | Concluído | 3ª | A equipe atribuiu as tentativas anteriores a leituras dos sensores que indicavam paredes mais próximas do que estavam. |

A meta funcional de alcançar a chegada foi atendida nos três percursos. A meta de concluir na primeira tentativa foi alcançada nos dois labirintos 4×4; no 8×4, a conclusão ocorreu na terceira. As leituras de distância mostraram-se um fator determinante para o desempenho, reforçando a necessidade de combinar filtragem, calibração e conferência da posição física. Os tempos totais de execução e o parecer formal do orientador não foram informados para este fechamento, portanto não são atribuídos valores de tempo ou nota.

A plataforma permite acompanhar o mapa, a posição estimada, o estado do robô e as métricas recebidas, além de iniciar e interromper missões. Os mapas e trajetos das tentativas podem ser preservados no armazenamento local do navegador. O backend também contém a implementação de sessões, eventos e persistência em banco; os ensaios Bluetooth mais recentes utilizaram o modo de monitoramento ao vivo, sem PostgreSQL configurado. Assim, o registro local dos mapas e o histórico central devem ser avaliados de acordo com o modo de operação utilizado.

### Consolidação financeira

O [orçamento](<6 - Orçamento.md>) foi atualizado com os valores realizados informados pela equipe, que confirmou a aquisição e a utilização dos itens originalmente previstos pelos mesmos preços. Durante a execução, foram acrescentados uma placa perfurada, duas reimpressões por correções de design e outro regulador buck para substituir o componente que queimou.

| Componente | Previsto | Realizado |
|---|---:|---:|
| Equipamentos e materiais | R$ 626,01 | R$ 669,01 |
| Serviços e frete | R$ 50,90 | R$ 110,90 |
| **Desembolso financeiro** | **R$ 676,91** | **R$ 779,91** |
| Valor aproximado por integrante — 19 integrantes | R$ 35,63 | R$ 41,05 |

| Gasto adicional | Valor realizado |
|---|---:|
| Placa perfurada | R$ 20,00 |
| Duas reimpressões 3D — valor total | R$ 60,00 |
| Regulador buck de reposição | R$ 23,00 |
| **Total adicional** | **R$ 103,00** |

O acréscimo de aproximadamente **15,2%** em relação ao desembolso previsto corresponde às despesas adicionais de montagem, fabricação e reposição informadas pela equipe. As reimpressões evidenciaram a necessidade de reservar recursos para revisões de projeto após a montagem, e a substituição do regulador mostrou a importância de prever reposição de componentes.

### Lições aprendidas

| Situação encontrada | Ajuste ou aprendizado para o projeto |
|---|---|
| Motor travado e dificuldade de rotação que persistia em parte dos testes. | Um motor foi substituído; identificou-se também que o disco do encoder raspava na bateria. Durante os ajustes, a bateria foi elevada provisoriamente com espumas e foi prevista uma peça mais alta do chassi. A inspeção de folgas mecânicas passou a integrar o diagnóstico antes de atribuir a falha ao código. |
| Leituras inconsistentes dos sensores de parede. | A equipe revisou a fiação e a alimentação, passou os HC-SR04 para 5 V e ajustou a calibração e a filtragem. O tratamento de ruído precisa ser acompanhado de uma montagem elétrica compatível com os componentes. |
| Deriva de orientação e diferenças entre as rodas. | A calibração dos encoders e da IMU e os ajustes de controle de rumo foram importantes para aproximar o movimento executado do movimento solicitado. |
| Curvas com aproximação da quina ou necessidade de reposicionamento. | A geometria do robô e a posição do eixo precisaram ser consideradas na estratégia de curva. Giros em área aberta e curvas no labirinto exigiram avaliações próprias. |
| Uso frequente do USB durante o desenvolvimento. | O cabo facilitou a gravação e os diagnósticos, mas podia interferir no movimento. Os ensaios sem cabo foram importantes para avaliar o protótipo na configuração de operação por bateria. |
| Duas reimpressões e necessidade de repor um regulador queimado. | As revisões de design e a substituição de componentes integraram o desenvolvimento do protótipo. O fechamento registrou os gastos adicionais e a necessidade de prever uma reserva para fabricação e reposição. |
| Resultados de testes isolados diferentes do comportamento integrado. | A validação foi organizada em etapas, mantendo a distinção entre simulação, testes automatizados, bancada e percurso físico. A integração revelou dependências que não apareciam no ensaio de um único componente. |
| Documentos, requisitos e versões de código evoluindo em paralelo. | Issues, relatórios e histórico de alterações deram suporte à coordenação. O fechamento exige conciliar as versões, atualizar indicadores administrativos e associar os resultados às condições em que foram obtidos. |

### Recomendações para projetos futuros

1. **Integrar os subsistemas mais cedo.** Reservar ciclos de teste do robô completo desde as primeiras versões, incluindo alimentação por bateria e comunicação durante o movimento.
2. **Definir interfaces físicas antes da fabricação.** Verificar a distância entre bateria, encoders e rodas, o acesso aos conectores e a posição dos sensores; reservar folgas para montagem e manutenção.
3. **Validar alimentação sob carga dinâmica.** Conferir a tensão nos pontos de alimentação da lógica e o comportamento ao iniciar os motores, distinguindo queda de comunicação, parada controlada e reinicialização.
4. **Comparar estratégias em condições repetíveis.** Usar os mesmos mapas, orientação inicial, piso e condição de bateria; medir tempo até a chegada, células percorridas, curvas, recuos e intervenções. Calibrar custos de movimento antes de escolher um planejador por tempo.
5. **Consolidar as evidências de operação e de dados.** Registrar a versão usada, o resultado de cada tentativa e o modo de persistência; manter o teste do histórico com banco real separado do monitor ao vivo e do armazenamento no navegador.
6. **Atualizar o planejamento e o orçamento junto às entregas.** Registrar datas efetivas e valores pagos durante o desenvolvimento, incluindo reposições e fabricação, para facilitar a comparação entre previsto e realizado no encerramento.

### Questões em aberto

| Ponto de consolidação | Situação no encerramento | Encaminhamento |
|---|---|---|
| Estabilidade do Bluetooth durante a movimentação | Nos ensaios recentes foram observadas quedas ao acionar o movimento. A causa não foi determinada. O firmware também executa parada controlada quando perde a comunicação em uma missão remota. | Capturar os registros da ESP e verificar comunicação e alimentação sob carga antes de atribuir a ocorrência a reinício da placa ou defeito do rádio. |
| Histórico central e ensaios finais de software | A arquitetura com banco está implementada; os ensaios de monitoramento recentes ocorreram sem PostgreSQL. O registro da execução final do cenário E2E com banco real deve ser consolidado no relatório de software. | Registrar a execução final do fluxo completo de sessão, telemetria, eventos e consulta, identificando o ambiente usado. |

## Conclusões

O projeto consolidou um protótipo de Micromouse com integração entre mecânica, energia, eletrônica e software, além de uma plataforma própria de acompanhamento. Segundo os resultados finais informados pela equipe, o robô concluiu os três percursos apresentados: os dois 4×4 na primeira tentativa e o 8×4 na terceira. Foram produzidos os projetos, o firmware, a aplicação web e os registros de teste que sustentam a compreensão do funcionamento e das decisões de engenharia adotadas.

A principal contribuição do trabalho foi a construção conjunta de uma solução que depende de interfaces entre áreas: a folga mecânica interfere na rotação, a alimentação influencia a aquisição e a comunicação, e a qualidade das medições condiciona o controle e a navegação. As correções realizadas ao longo dos ensaios transformaram essas relações em aprendizados documentados para a equipe.

O encerramento reúne as entregas, os resultados finais informados, a avaliação dos integrantes e o desembolso de R$ 779,91, preservando a continuidade do projeto por meio do código, dos desenhos, da documentação e das evidências. O trabalho oferece uma base para novas melhorias de repetibilidade, sensoriamento e comunicação durante o movimento, apoiadas na experiência adquirida ao construir e integrar o robô.
