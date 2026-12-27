# Robô Autoequilibrante com Geração de Caminhos Paramétricos

Repositório destinado ao armazenamento dos códigos-fonte, bibliotecas e arquivos desenvolvidos durante o Trabalho de Conclusão de Curso (TCC) em Engenharia de Computação, cujo objetivo foi implementar um sistema de controle para um robô móvel autoequilibrante de duas rodas, utilizando um controlador PID para manutenção do equilíbrio e equações paramétricas para a geração de caminhos.

## Sobre o projeto

O projeto consiste no desenvolvimento de um robô móvel de duas rodas capaz de manter seu equilíbrio de forma autônoma e executar diferentes caminhos previamente definidos matematicamente.

O sistema utiliza um ESP32 como unidade de processamento e um sensor MPU6050, com Digital Motion Processor (DMP), para obter a inclinação do robô. A manutenção do equilíbrio é realizada por meio de um controlador proporcional-integral-derivativo (PID), responsável por ajustar a atuação dos motores de corrente contínua.

Além do controle de equilíbrio, foram implementadas rotinas para execução de caminhos retilíneos, circulares e senoidais, utilizando equações paramétricas.

## Tecnologias e componentes utilizados

- **ESP32:** microcontrolador responsável pelo processamento e execução dos algoritmos de controle.
- **MPU6050:** sensor inercial utilizado para obtenção da inclinação do robô.
- **DMP (Digital Motion Processor):** processamento interno dos dados do sensor para obtenção das informações de orientação.
- **Controlador PID:** algoritmo utilizado para manutenção do equilíbrio.
- **L298N:** módulo de acionamento dos motores.
- **Motores DC:** responsáveis pela movimentação do robô.
- **Arduino IDE:** ambiente de desenvolvimento e compilação dos códigos.

## Organização do repositório

O repositório está organizado em duas pastas principais:

### `Bibliotecas/`

Contém arquivos de bibliotecas utilizadas no desenvolvimento e na comunicação com os componentes do projeto.

### `Codigos/`

Contém os códigos-fonte desenvolvidos durante as diferentes etapas de implementação, testes e validação do robô.

| Diretório/Arquivo                    | Descrição                                                           |
| ------------------------------------ | ------------------------------------------------------------------- |
| `Balanced_RobotReto`                 | Código relacionado à execução do caminho retilíneo.                 |
| `Balanced_RobotSenoidal_Parametrica` | Implementação do caminho senoidal utilizando equações paramétricas. |
| `Balanced_RobotV3_PIDM`              | Versão responsável apenas pelo auto-equilíbrio do robô.             |
| `Balanced_RobotV5`                   | Código relacionado à execução do caminho circular.                  |
| `calibrarDMP`                        | Código auxiliar para testes e calibração do DMP.                    |
| `calibrarMPU`                        | Código auxiliar para calibração do MPU6050.                         |
| `testeMPU`                           | Testes iniciais com o sensor MPU6050.                               |
| `testeMPUAtualizado`                 | Versão atualizada dos testes com o sensor.                          |
| `testeMPU_DMP`                       | Testes utilizando o processamento DMP do sensor.                    |
| `testeMotores`                       | Testes de acionamento dos motores.                                  |
| `Diagrama de Pinagem.jpeg`           | Imagem de referência das conexões e da pinagem dos componentes.     |
| `LICENSE`                            | Arquivo de licença do repositório.                                  |

## Funcionamento do sistema

O funcionamento do robô é dividido em duas partes principais:

**1. Controle de equilíbrio**

O sensor MPU6050 fornece os dados de inclinação utilizados pelo controlador PID. A partir do erro entre o ângulo medido e o valor de referência (0°), o controlador calcula a ação de correção aplicada aos motores, buscando manter o robô na posição vertical.

**2. Geração e execução dos caminhos**

A movimentação é realizada por meio de equações paramétricas que descrevem as coordenadas do caminho desejado ao longo do tempo. Foram implementadas três configurações:

- Caminho retilíneo;
- Caminho circular;
- Caminho senoidal.

A execução dos caminhos ocorre em malha aberta, sem utilização de encoders ou sistema de localização para realimentação da posição. Dessa forma, o controle PID permanece responsável pelo equilíbrio, enquanto os comandos de movimentação são definidos pelas rotinas de cada caminho.

## Principais características

- Controle de equilíbrio utilizando PID;
- Aquisição e processamento da inclinação por meio do MPU6050 com DMP;
- Execução em tempo real utilizando ESP32;
- Geração de caminhos por equações paramétricas;
- Implementação de caminhos retilíneos, circulares e senoidais;
- Acionamento independente dos motores para controle da movimentação.

## Autor

**Anthony Matheus Nascimento Freitas**

Graduando em Engenharia de Computação pela Universidade Federal Rural do Semi-Árido (UFERSA).

Este repositório faz parte do Trabalho de Conclusão de Curso desenvolvido na área de robótica móvel e sistemas de controle.

---

Desenvolvido como parte do Trabalho de Conclusão de Curso em Engenharia de Computação – UFERSA.
