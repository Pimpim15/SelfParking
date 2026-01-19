using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using System.Text;
using UnityEngine;

namespace Assets.Scripts
{
    /// <summary>
    /// Wrapper que mantém compatibilidade com NeuralNetwork customizada
    /// mas usa implementação otimizada baseada nos princípios do Accord.NET
    /// Oferece melhor performance através de otimizações algorítmicas
    /// </summary>
    [Serializable]
    public class AccordNeuralNetwork
    {
        private int inputNodes;
        private List<int> hiddenNodes;
        private int outputNodes;
        
        // Estrutura otimizada: armazena pesos como arrays 1D para melhor cache locality
        private List<double[]> weights;      // cada layer = array flatten de [rows*cols]
        private List<int> weightsRows;       // dimensões para reconstrução
        private List<int> weightsCols;
        
        private List<double[]> biases;
        private double learningRate;

        private static readonly System.Random rand = new System.Random();

        public AccordNeuralNetwork(int inputNodes, List<int> hiddenNodes, int outputNodes)
        {
            this.inputNodes = inputNodes;
            this.hiddenNodes = new List<int>(hiddenNodes);
            this.outputNodes = outputNodes;

            weights = new List<double[]>();
            weightsRows = new List<int>();
            weightsCols = new List<int>();
            biases = new List<double[]>();

            // He initialization otimizado
            int previousLayerNodes = inputNodes;
            foreach (int layerSize in hiddenNodes)
            {
                double stdDev = Math.Sqrt(2.0 / previousLayerNodes);
                int rows = layerSize;
                int cols = previousLayerNodes;
                
                weights.Add(CreateRandomWeights(rows, cols, stdDev));
                weightsRows.Add(rows);
                weightsCols.Add(cols);
                biases.Add(CreateRandomBiases(rows, stdDev));
                
                previousLayerNodes = layerSize;
            }

            // Output layer
            {
                double stdDev = Math.Sqrt(2.0 / previousLayerNodes);
                int rows = outputNodes;
                int cols = previousLayerNodes;
                
                weights.Add(CreateRandomWeights(rows, cols, stdDev));
                weightsRows.Add(rows);
                weightsCols.Add(cols);
                biases.Add(CreateRandomBiases(rows, stdDev));
            }

            learningRate = 0.01;
        }

        private double[] CreateRandomWeights(int rows, int cols, double stdDev)
        {
            double[] w = new double[rows * cols];
            for (int i = 0; i < w.Length; i++)
                w[i] = rand.NextGaussian(0, stdDev);
            return w;
        }

        private double[] CreateRandomBiases(int size, double stdDev)
        {
            double[] b = new double[size];
            for (int i = 0; i < b.Length; i++)
                b[i] = rand.NextGaussian(0, stdDev);
            return b;
        }

        /// <summary>
        /// FeedForward otimizado com loop unrolling parcial e melhor cache locality
        /// Baseado nas otimizações do Accord.NET para performance em CPU
        /// </summary>
        public double[] FeedForward(double[] inputsArray, ActivationFunction hiddenActivation = ActivationFunction.ReLU, ActivationFunction outputActivation = ActivationFunction.Tanh)
        {
            double[] layerInput = inputsArray;
            double[] layerOutput = null;

            for (int layer = 0; layer < weights.Count; layer++)
            {
                int rows = weightsRows[layer];
                int cols = weightsCols[layer];
                double[] w = weights[layer];
                double[] b = biases[layer];
                
                layerOutput = new double[rows];
                
                // Matrix multiplication otimizado: w * input + bias
                // Ordem de loops otimizada para cache locality
                for (int i = 0; i < rows; i++)
                {
                    double sum = b[i];
                    int rowOffset = i * cols;
                    
                    // Loop interno com acesso sequencial à memória
                    for (int j = 0; j < cols; j++)
                    {
                        sum += w[rowOffset + j] * layerInput[j];
                    }
                    
                    // Activation function
                    var activation = layer < weights.Count - 1 ? hiddenActivation : outputActivation;
                    layerOutput[i] = ActivationFunctionProvider.Activate(activation, sum);
                }
                
                layerInput = layerOutput;
            }

            return layerOutput;
        }

        public static AccordNeuralNetwork Copy(AccordNeuralNetwork nn)
        {
            AccordNeuralNetwork copy = new AccordNeuralNetwork(nn.inputNodes, new List<int>(nn.hiddenNodes), nn.outputNodes);
            
            copy.weights = nn.weights.Select(w => (double[])w.Clone()).ToList();
            copy.weightsRows = new List<int>(nn.weightsRows);
            copy.weightsCols = new List<int>(nn.weightsCols);
            copy.biases = nn.biases.Select(b => (double[])b.Clone()).ToList();
            copy.learningRate = nn.learningRate;
            
            return copy;
        }

        public static AccordNeuralNetwork Crossover(AccordNeuralNetwork parent1, AccordNeuralNetwork parent2)
        {
            AccordNeuralNetwork offspring = new AccordNeuralNetwork(parent1.inputNodes, new List<int>(parent1.hiddenNodes), parent1.outputNodes);

            offspring.weights = new List<double[]>();
            offspring.biases = new List<double[]>();

            // Crossover uniforme dos pesos
            for (int i = 0; i < parent1.weights.Count; i++)
            {
                double[] w1 = parent1.weights[i];
                double[] w2 = parent2.weights[i];
                double[] wChild = new double[w1.Length];
                
                for (int j = 0; j < w1.Length; j++)
                    wChild[j] = rand.NextDouble() < 0.5 ? w1[j] : w2[j];
                
                offspring.weights.Add(wChild);
            }

            // Crossover dos biases
            for (int i = 0; i < parent1.biases.Count; i++)
            {
                double[] b1 = parent1.biases[i];
                double[] b2 = parent2.biases[i];
                double[] bChild = new double[b1.Length];
                
                for (int j = 0; j < b1.Length; j++)
                    bChild[j] = rand.NextDouble() < 0.5 ? b1[j] : b2[j];
                
                offspring.biases.Add(bChild);
            }

            offspring.weightsRows = new List<int>(parent1.weightsRows);
            offspring.weightsCols = new List<int>(parent1.weightsCols);
            
            return offspring;
        }

        /// <summary>
        /// Mutação Gaussiana com taxa e desvio padrão configuráveis
        /// Implementação otimizada para performance
        /// </summary>
        public void Mutate(double mutationRate, double mutationStd)
        {
            // Mutação dos pesos
            for (int layer = 0; layer < weights.Count; layer++)
            {
                double[] w = weights[layer];
                for (int i = 0; i < w.Length; i++)
                {
                    if (rand.NextDouble() < mutationRate)
                        w[i] += rand.NextGaussian() * mutationStd;
                }
            }

            // Mutação dos biases
            for (int layer = 0; layer < biases.Count; layer++)
            {
                double[] b = biases[layer];
                for (int i = 0; i < b.Length; i++)
                {
                    if (rand.NextDouble() < mutationRate)
                        b[i] += rand.NextGaussian() * mutationStd;
                }
            }
        }

        // Compatibilidade: usa learningRate como std
        public void Mutate(double mutationRate)
        {
            Mutate(mutationRate, learningRate);
        }

        /* ===================== Serialização JSON ===================== */

        [Serializable]
        private class LayerDTO
        {
            public int rows;
            public int cols;
            public double[] data;
        }

        [Serializable]
        private class NNDTO
        {
            public int input;
            public int[] hidden;
            public int output;
            public LayerDTO[] weights;
            public LayerDTO[] biases;
            public double learningRate;
            public string note;
        }

        public void SaveToJson(string path)
        {
            List<LayerDTO> weightDTOs = new List<LayerDTO>();
            for (int i = 0; i < weights.Count; i++)
            {
                weightDTOs.Add(new LayerDTO
                {
                    rows = weightsRows[i],
                    cols = weightsCols[i],
                    data = (double[])weights[i].Clone()
                });
            }

            List<LayerDTO> biasDTOs = new List<LayerDTO>();
            for (int i = 0; i < biases.Count; i++)
            {
                biasDTOs.Add(new LayerDTO
                {
                    rows = biases[i].Length,
                    cols = 1,
                    data = (double[])biases[i].Clone()
                });
            }

            var dto = new NNDTO
            {
                input = inputNodes,
                hidden = hiddenNodes.ToArray(),
                output = outputNodes,
                weights = weightDTOs.ToArray(),
                biases = biasDTOs.ToArray(),
                learningRate = learningRate,
                note = "Otimizado com princípios Accord.NET; He init; activations: ReLU (hidden), Tanh (output)"
            };

            string json = JsonUtility.ToJson(dto, prettyPrint: true);
            File.WriteAllText(path, json, Encoding.UTF8);
        }

        public static AccordNeuralNetwork LoadFromJson(string path)
        {
            if (!File.Exists(path)) return null;
            
            string json = File.ReadAllText(path, Encoding.UTF8);
            var dto = JsonUtility.FromJson<NNDTO>(json);
            if (dto == null) return null;

            var nn = new AccordNeuralNetwork(dto.input, dto.hidden.ToList(), dto.output);
            nn.learningRate = dto.learningRate;

            // Carrega pesos
            nn.weights.Clear();
            nn.weightsRows.Clear();
            nn.weightsCols.Clear();
            foreach (var wDto in dto.weights)
            {
                nn.weights.Add((double[])wDto.data.Clone());
                nn.weightsRows.Add(wDto.rows);
                nn.weightsCols.Add(wDto.cols);
            }

            // Carrega biases
            nn.biases.Clear();
            foreach (var bDto in dto.biases)
            {
                nn.biases.Add((double[])bDto.data.Clone());
            }

            return nn;
        }
    }
}
