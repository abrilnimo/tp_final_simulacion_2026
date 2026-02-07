# TP_Final_Simulacion
Repositorio digital con todo el material del trabajo 


## **Optimización de vigilancia de drones en barrios privados mediante simulación**

## Contexto

Un barrio privado de aproximadamente 440 hectáreas requiere vigilancia continua para garantizar la seguridad de sus residentes. Previamente se contaba con un sistema de cámaras fijo, con ángulos limitados, generando puntos ciegos. A su vez, esto requería numerosos operadores para poder vigilar las cámaras. Es por ello que se decidió implementar un sistema de patrullaje con drones logrando reducir la cantidad de personal necesario para mantener el barrio seguro. 

Actualmente, el sistema de seguridad cuenta con 3 drones de patrullaje y 1 de intervención, los cuales realizan recorridos periódicos sobre el perímetro y el interior del barrio. Sin embargo, se sospecha que esta cantidad resulta insuficiente para cubrir de manera adecuada todos los incidentes de seguridad, especialmente durante ciertos períodos del día donde la actividad es mayor. 

Los incidentes ocurren según una función de densidad de probabilidad (fdp) que modela el intervalo entre incidentes (II), medido en minutos. Estos incluyen, entre otros: visualización de intrusos, activación de sensores domiciliarios, alarmas perimetrales y detección de humo.

Cada dron posee una batería de capacidad limitada. El tiempo de vuelo de cada dron depende de su tipo, de patrullaje o de intervención, y en cada caso está modelado por su correspondiente fdp (TVP y TVI). El índice de descarga de los drones está dado por dos fdps (PDBP, PDBI). Cuando un dron agota su batería, debe entrar en carga y no puede cumplir ninguna función operativa. El tiempo de carga de batería de los mismos se encuentra dada por una función lineal derivada de las especificaciones de los manuales de usuario oficiales. 

Los drones de patrullaje vuelan a una altura fija de 40 metros, con una cámara cuya cobertura permite observar solo una fracción del área total del barrio en cada instante. Al momento de un patrullaje siempre habrá como máximo un drone dedicado al mismo, ya que por la distancia del barrio es suficiente para detectar una gran cantidad de incidentes y configurar más de uno para volar en simultáneo agrega mucha complejidad operativa. Como consecuencia, no todos los incidentes pueden ser detectados directamente por patrullaje aéreo. Tras el análisis de frecuencia de delitos, los incidentes se clasifican en dos grandes grupos según su naturaleza de detección:

1. **Incidentes de Detección por Alerta (52,7%):** corresponden a eventos que generan un aviso automático o humano inmediato (Robos a Domicilio, Pánico, etc.). Estos incidentes son detectados independientemente de la configuración de los drones y disparan la solicitud directa de intervención.  
     
2. **Incidentes de Detección por Patrullaje (47,3%):** corresponden a eventos que ocurren en la vía pública o perímetro (Vandalismo, Intrusión, Robo Vehicular). La detección de este grupo depende enteramente de la capacidad visual del sistema en ese instante.

Para modelar esta capacidad, se utiliza el Ancho de Barrido (AB) como variable de control (dependiendo del modelo de la cámara montada en el drone). Este valor representa el ancho de la franja de terreno (en metros) que la cámara del drone es capaz de captar en una pasada. 

Hasta el momento evaluamos 3 tipos de cámaras según el sensor que tienen:

* Sensor CMOS 4/3 Integrado → AB \= 72 metros  
* Lente DL 18mm F2.8 → AB \= 110 metros  
* Sensor H20 Series → AB \= 138 metros


Se compra una cámara por cada drone de patrullaje alquilado. Todas tienen pesos similares por lo que no influyen en el comportamiento en vuelo del drone. 

La probabilidad de detección P(det) se calcula como la relación directa entre lo que ve la cámara y el ancho total de la zona a cubrir:

Pdet=AB x LrutaAtotal \* PDP

Donde:

* *AB:* Ancho de Barrido  
* *Lruta:* Longitud total de la ruta del recorrido de patrullaje  
* *Atotal**:*** Superficie total del barrio  
* *PDP:* Probabilidad de Detección de Incidentes por Patrullaje

La probabilidad de no detectar el incidente es la siguiente:

Pnodet=1- Pdet 

De esta forma, el bloque del **47,3%** de incidentes se ve afectado por esta fórmula: si se invierte en mejores cámaras (AB), la probabilidad sube y una mayor cantidad de estos incidentes pasarán de ser "No Detectados" a "Detectados Exitosamente".

Si ocurre un incidente que debería ser detectado por patrullaje, pero no hay drones en vuelo, dicho incidente se considera no detectado.

Se consideran dos tipos distintos de drones, con diferentes características operativas y de costo: 

* **Drones de Patrullaje (Tipo P):** Son más livianos y están diseñados exclusivamente para recorrer el barrio y detectar incidentes. Tienen menor consumo de batería por minuto de vuelo.  
    
* **Drones de Intervención (Tipo I):** Son más pesados, con cámaras de mayor definición y sensores especializados. Se utilizan únicamente para atender incidentes detectados. Tienen un mayor consumo de batería.

Cuando un incidente es detectado (ya sea por patrullaje o por alerta externa), se intenta enviar un dron de intervención completamente cargado para atenderlo. El tiempo de atención del incidente (TA) sigue una fdp. El drone que se encontraba realizando el patrullaje continúa con el mismo.

Durante la atención de un incidente el dron de intervención queda completamente comprometido y **no puede cubrir otros eventos**.

Se considera que un incidente está realmente resuelto solo si fue atendido por un dron de intervención dentro de un tiempo operativo. Es decir, que dependiendo del incidente el drone filmará la situación hasta que sea resuelto por el personal o profesional correspondiente, aportando un ángulo adicional que facilita su trabajo y la resolución del problema. Si no hay drones disponibles al momento de la detección, el incidente queda como no resuelto y contabiliza como falla del sistema.

Para evaluar la rentabilidad del sistema, el modelo de costos desglosa el alquiler de los equipos con su respectivo equipamiento óptico. Se establece un **costo base operativo** de **USD 1.500** mensuales por cada **Dron de Patrullaje**, el cual incluye la cámara instalada con la configuración estándar (AB \= 72 m). Si se desea instalar una cámara con un mayor ancho de barrido esto supondrá un costo adicional en el precio base:

* La lente **intermedia** (AB \= 110 m): **USD 120 adicionales**  
* El sensor de **alto rango** (AB \= 138 m): **USD 320 adicionales**

Por su parte, el **Dron de Intervención** tiene un costo fijo integral de **USD 4.500 mensuales**, dado que incluye hardware de alta definición no intercambiable. De este modo, el Costo Mensual (CM) del sistema varía dinámicamente según la cantidad de drones y la calidad tecnológica de los sensores elegidos para la flota de patrullaje.

## 

## Análisis previo

### Variables

| Tipo |  | Nombre | Descripción |
| :---: | :---- | ----- | ----- |
| Exógenas | **Datos** | II, TA, TVP, TVI, PDBP, PDBI | II: Intervalo entre Incidentes ***(mins)*** TA: Tiempo de Atención de Incidente  ***(mins)*** TVP: Tiempo de Vuelo de un Drone de Patrullaje ***(mins)*** TVI: Tiempo de Vuelo de un Drone de Intervención ***(mins)*** PDBP: Índice de Descarga de Batería de Dron de Patrullaje ***(%/min)*** PDBI: Índice de Descarga de Batería de Dron de Intervención ***(%/min)*** |
|  | **Control** | DI, DP, FS, AB | DI: Cantidad de Drones de Intervención, DP: Cantidad de Drones de Patrullaje  FS: Frecuencia de Salida de los Drones **(mins)** AB: Ancho de Barrido **(metros)** |
| Endógenas | **Resultado** | PTOI(i), PTOP(i), PINC, PIND, PTA, CM | PTOI(i): Porcentaje de Tiempo Ocioso de cada Drone de Intervención ***(%)*** PTOP(i): Porcentaje de Tiempo Ocioso de cada Drone de Patrullaje ***(%)***  PINC: Porcentaje de Incidentes no Cubiertos por falta de drones ***(%)*** PIND: Porcentaje de Incidentes no Detectados ***(%)*** PTA: Porcentaje de Tiempo Atrasado por falta de drones de patrullaje ***(%)***  CM: Costo Mensual ***($)*** |
|  | **Estado** | TCI(i), TCP(j) | TCI(i): Tiempo Comprometido de cada Drone de Intervención  TCP(j): Tiempo Comprometido de cada Drone de Patrullaje  |

**Cantidad de simulaciones:** 1            **Metodología:** Evento a Evento

### Escenarios

* Actual:  
  * DI \= 1  
  * DP \= 3  
  * FS \= 30  
  * AB \=  72


* Con mayor cobertura:  
  * DI \= 1  
  * DP \= 5  
  * FS \= 15  
  * AB \=  110


* Con mejor atención:  
  * DI \= 2  
  * DP \= 3  
  * FS \= 60  
  * AB \=  110

### Eventos

**TEI:**

| Evento | EFNC | EFC | Condición |
| ----- | ----- | :---: | :---: |
| **Patrullaje de Drone** | **Patrullaje de Drone**  | **\-** | **\-** |
| **Incidente** | **Incidente** | **\-** | **\-** |

**TEF:** 

* **TPP: Tiempo Próximo Patrullaje del Drone**  
* **TPI: Tiempo Próximo Incidente**

## Anexos

### Dron de Patrullaje

Para el análisis operativo y los parámetros técnicos del dron de patrullaje, se adopta como modelo de referencia el **DJI Mavic 3 Pro**, conforme a las especificaciones oficiales detalladas en el *Manual de Usuario del DJI Mavic 3 Pro*. Todas las estimaciones de tiempos de carga, comportamiento térmico y requerimientos de operación se derivan exclusivamente de ese documento.

#### Cálculo del porcentaje de carga por minuto

El manual especifica que la batería inteligente del DJI Mavic 3 Pro (77 Wh, 5000 mAh) requiere **aproximadamente 1 hora y 20 minutos** para completar una carga completa cuando se utiliza el adaptador **USB-C DJI de 100 W**.

Considerando que el ciclo de carga completo (0% a 100%) requiere un tiempo total de 80 minutos y asumiendo una tasa de transferencia de energía lineal, se determina el tiempo restante de carga en función del porcentaje actual (***pbateria***) mediante la siguiente fórmula:

Tcarga(pbateria)=100-pbateria0,8  
Donde:

* ***pbateria***: porcentaje de batería del drone en el momento de llegar a la estación de carga

**Supuesto:** en la fase final del ciclo de carga la velocidad puede disminuir debido al balanceo automático de celdas, tal como indica el manual. Sin embargo, el valor utilizado corresponde a un promedio sobre todo el ciclo y, para fines de modelización, en este estudio **no se contempla dicha reducción**, adaptándose una tasa de carga constante.

El manual especifica que la batería **no debe cargarse inmediatamente después del vuelo** y que el proceso de carga solo puede iniciarse cuando la temperatura de la batería se encuentre dentro del rango permitido de 5 °C a 40 °C, siendo 22–28 °C el rango recomendado para una carga óptima y evitar degradar la batería.

Por esta razón, y con el objetivo de priorizar la seguridad operativa y preservar la vida útil de los componentes, se decidió establecer un **tiempo de enfriamiento fijo de 20 minutos** inmediatamente después de que el dron arriba a la base, previo a cualquier intento de carga.

### Dron de Incidente

Para la unidad de intervención, se replica el modelo operativo detallado en la sección Dron de Patrullaje, sustituyendo las variables de entrada por las especificaciones técnicas de la serie **DJI Matrice 30T** y su estación de carga BS30.

#### Cálculo del porcentaje de carga por minuto

A diferencia del cargador del Mavic 3 Pro, la estación BS30 gestiona dos baterías simultáneamente con refrigeración activa. Según el manual, **el ciclo 0-100% toma 60 minutos**. 

Esto modifica la tasa de transferencia en la fórmula de tiempo restante:

Tcarga(pbateria)=100-pbateria0,6

Aunque se mantiene la premisa de no cargar inmediatamente tras el vuelo, se ha incrementado el tiempo de seguridad **a 30 minutos** debido al perfil de misión del Dron de Incidente.

### Datasets

#### Incidentes

Dataset: [https://data.seattle.gov/Public-Safety/SPD-Crime-Data-2008-Present/tazs-3rd5/data\_preview](https://data.seattle.gov/Public-Safety/SPD-Crime-Data-2008-Present/tazs-3rd5/data_preview)

De este dataset se eligieron algunos tipos de robos para sacar la estadística de la probabilidad de ocurrencia de los tipos de incidentes.

Para ello se agrupó de la siguiente forma:

* Detección por drones:  
  * Destruction/Damage/Vandalism (lo ve un drone)  
  * Trespass of Real Property (Intrusión, lo ve un drone)  
  * Curfew/Loitering/Vagrancy(Merodeo / Vagancia / Violación Toque Queda, lo ve un drone)

	  
Estas 3 tienen **1533 registros**

* Detección por alertas:  
  * Burglary/Breaking & Entering (alarma domiciliaria)  
  * Robbery (Reporte vecinal/botón de pánico)  
  * Disorderly Conduct (ruidos molestos, reporte vecinal)

Estos 3 tienen **1705 registros**

De estos datos se obtienen los porcentajes: 

* Detección por drones \=1533(1533 \+ 1705)=0,47347,3%  
* Detección por alertas  \=1705(1533 \+ 1705)=0,52752,7%

#### Tiempo de Vuelo  y Batería Restante

Dataset:  
[https://www.kaggle.com/datasets/datasetengineer/surveildrone-net23](https://www.kaggle.com/datasets/datasetengineer/surveildrone-net23)

[https://www.kaggle.com/datasets/samsudeenashad/supplemental-drone-telemetry-data-and-operations-log?resource=download](https://www.kaggle.com/datasets/samsudeenashad/supplemental-drone-telemetry-data-and-operations-log?resource=download)

#### Tiempo de Atención

Dataset:

[https://www.kaggle.com/datasets/datasetengineer/drone-assisted-disaster-tokyo-operations](https://www.kaggle.com/datasets/datasetengineer/drone-assisted-disaster-tokyo-operations)

[https://www.kaggle.com/datasets/datasetengineer/integrated-emergency-response-dataset-ierad](https://www.kaggle.com/datasets/datasetengineer/integrated-emergency-response-dataset-ierad)

[https://www.kaggle.com/datasets/corefinder/simdrone-emergency-uav-dataset](https://www.kaggle.com/datasets/corefinder/simdrone-emergency-uav-dataset)


# Links relacionados

## Canva (PPT)

[https://www.canva.com/design/DAG5kveYyrs/vqzTcl_oVHfWxiEA4EgoVQ/editutm_content=DAG5kveYyrs&utm_campaign=designshare&utm_medium=link2&utm_source=sharebutton](https://www.canva.com/design/DAG5kveYyrs/vqzTcl_oVHfWxiEA4EgoVQ/edit)

