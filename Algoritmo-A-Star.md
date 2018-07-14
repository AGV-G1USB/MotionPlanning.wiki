# Algoritmo de Planificación de trayectorias: A STAR

## Algoritmo

El desarrollo del algoritmo se basa en la definición de dos conjuntos de nodos pertenecientes a las divisiones de la pista, los todos los nodos sin evaluar (lista abierta) y los nodos evaluados (lista vacía), así como la definición del nodo padre, que es el nodo del cual se genera otro nodo como posible candidato de la trayectoria. Además, el recorrido de los nodos está basado en los siguientes parámetros que se definen para cada uno de los nodos: 

* Parámetro G: Se define como el costo de ir desde el nodo padre al nodo actual, se basa en el cálculo de la distancia euclideana desde cada nodo a los nodos adyacentes. En este caso, se tomó el costo para los nodos cuyo movimiento consistía en dar un paso horizontal o vertical, como uno "1"; y para aquellos nodos en los que el movimiento consistía en un paso en diagonal, el nodo estada dado por un factor de la raíz cuadrática de dos, "sqrt(2)". 
* Parámetro H: Se define como la distancia euclideana mínima y óptima desde el nodo evaluado hasta el nodo objetivo, sin tomar en cuenta la ubicación o presencia de obstáculos en la pista. 
* Parámetro F: Se define como la suma algebraica de los parámetros G y H. 

"""
ALGORITMO
Planificación de trayectoria con el algoritmo A*

0. La celda de origen se añade a la lista abierta

1. Se extrae el primer elemento de la lista abierta y se inserta en la lista cerrada 

2. Se escogen los nodos adyacentes al nodo escogido

3. Para cada nodo adyacente:

   a) Si el nodo es el objetivo, se ha construido exitosamente la trayectoria. Se recorre
      la cadena de padres en sentido inverso hasta llegar al origen
   b) Si el nodo es un obstáculo, éste se ignora
   c) Si el nodo está en la lista cerrada (ya fue evaluado), éste se ignora
   d) Si el nodo ya está en la lista abierta: 
      - Si su costo G es mejor que el actual se recalculan F, G y H, 
        y se coloca como padre el nodo extraído.
      - Si su costo G no es mejor que el actual, éste se ignora
   e) Para el resto de los nodos adyacentes, se establece como padre el nodo extraído y se
      recalculan F, G, H. Después se añaden a la lista abierta

4. Se ordena la lista abierta. Ésta es una lista ordenada de manera ascendente en función
   del valor F de las celdas

5. Volver al paso 1

Se parte de los parámetros de las posiciones de inicio (horizontal y vertical), las posiciones del objetivo (horizontal y vertical), las posiciones (horizontales y verticales) de los obstáculos, la resolución de las cuadrículas de la pista, y el radio asignado al robot. 

El procedimiento de la función, comienza inicializando el nodo de partida y el nodo de llegada con los parámetros recibidos, y ajustando las posiciones de los obstáculos a la resolución del mapa para poder definir la región de la pista donde se ubican los mismos. 

Luego, se procede a definir la forma de recorrido de las cuadrículas que en este caso se manejan como nodos del grafo de recorrido. Para cada nodo evaluado, se van a realizar comparaciones con los ocho nodos adyacentes, que son definidos con las posiciones en horizontal y vertical, respecto al nodo evaluado, y el costo del mismo """MODELO BASE PARA G""". 

Se procede a ejecutar los pasos del algoritmo, comenzando por definir las listas de los nodos evaluados (lista cerrada) y los nodos sin evaluar (lista abierta). Además, se agrega como primer elemento de la lista abierta el nodo de partida, que debe ser el primer elemento a ser evaluado. 

De forma correspondiente al primer paso, se debe extraer el primer nodo de la lista abierta y definirlo como el nodo actual de evaluación. Así como, se emplea una función que permite calcular la distancia euclidieana más cercana (distancia óptima) desde la coordenada del nodo actual hasta el nodo objetivo, de manera que se pueda asegurar que se recorren sólo los nodos que permiten llegar de la forma más rápida al objetivo sin tener que realizar el recorrido y evaluación de cada uno de los nodos de la pista. 

Posteriormente, se procede a extraer el primer elemento de la lista abierta y guardarlo en la lista cerrada, así como identificar los nodos adyacentes al nodo actual como modelo de movimiento o recorrido de trayectorias, lo que corresponde al segundo paso.

Posteriomente,es necesario evaluar en cuál de los tres casos posibles, del tercer paso, se encuentra el algoritmo: 

Caso A: Se verifica que las posiciones del nodo actual correspondan a las posiciones del nodo objetivo; de ser así, se detiene el recorrido de la pista así como la construcción de la trayectoria. 

Caso B: Se verifica que el nodo adyacente que está siendo evaluado no sea un obstáculo, así como se verifica la condición de coalición, que consiste en verificar que la distancia entre el nodo evaluado sea mayor que la relación entre el radio del robot y el tamaño de la cuadrícula considerada como nodo. 

Caso C: Se verifica que el nodo adyacente no haya sido evaluado previamente, es decir, que no pertenezca a la lista cerrada. 

Caso D: Se verifica que el nodo pertenezca a la lista abierta y se vuelven a calcular los valores de los costos F;G;H. 

Este procedimiento se realiza hasta que el nodo actual de evaluación corresponda con el nodo meta, en ese caso, se reconstruye la trayectoria final, con una función que permite determinar la trayectoria final para el recorrido del robot, partiendo de las posiciones del nodo de destino, el conjunto de todos los nodos ya evaluados, el tamaño de la pista y de las cuadrículas de la misma, y finalmente retorna las listas de las posiciones en horizontal y las posiciones en vertical del recorrido obtenido. 

Esta función consiste en extraer la información correspondiente de la posición y el costo más óptimo de los nodos evaluados, y almacenar dichas posiciones en las listas del recorrido final, para ser retornadas y enviadas como referencia al control del robot. 

## Implementación del algoritmo y otras consideraciones

recibe: start goal obstacles gridsize robotsize y def de las dimensiones de la pista

Se define una clase que especifica las características de cada uno de los nodos de la trayectoria: posición horizontal del nodo (x), posición vertical del nodo (y), costo del nodo y un identificador o bandera del nodo. 



## Referencias

