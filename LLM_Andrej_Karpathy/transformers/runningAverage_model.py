from pathlib import Path
import torch
import torch.nn as nn
import torch.nn.functional as F
from helpers import process_data, get_batch

class AverageLanguageModel(nn.Module):

    def __init__(self, vocab_size, embedding_dim):
        
        super().__init__()

        self.embedding = nn.Embedding(vocab_size, embedding_dim)
        self.linear = nn.Linear(embedding_dim, vocab_size)

    # forward pass expects the indices of the characters according to STOI
    def forward(self, inputs):

        # hence inputs = {in0, in1, in2, in3, and so on}
        # each is an integer: index associated to that character
        # input: (seq_length, )
        # the embedder just stacks the feature vector of the indexes in the input:
        # in this case, it will find the feature vectors of in0, in1 and so on
        # and stack them: so output will be 25*32 matrix which is x
        x = self.embedding(inputs)

        # Causal Running average (to replace old hidden states in RNN)
        # Since x: is 25*32, and 25 represents number of characters
        # 32 means number of features per character
        # we need to average out consecutive characters in the sequence, hence averaging on the row dim
        T = x.shape[0] # T is 25

        # counts becomes [1, 2, 3, 4, ...., 25]    
        counts = torch.arange(1, T+1, device=x.device).view(T, 1)

        # y is the running average vector
        ## y0=x0, y1 = (x0 + x1)/2; y2 = (x0+x1+x2)/3 and so on
        y = torch.cumsum(x, dim=0)/counts

        # propagate contextual representations forward
        # embedding layer + running average brought the characters from the index space to the contextual rep space
        # the linear layer takes it back to vocabulary-sized prediction scores.
        # logits shape: (25*32) * (32*71) = 25*71
        logits = self.linear(y)

        return logits

lyrics_path = Path(__file__).resolve().parents[1] / "RNNs" / "data" / "lyrics.txt"
text, stoi, itos, vocab, vocab_size = process_data(lyrics_path)
data = torch.tensor([stoi[ch] for ch in text], dtype=torch.long)

# model hyper-parameters
embedding_dim = 32 
seq_length = 25
learning_rate = 0.01
num_epochs = 10

# initialize model:
model = AverageLanguageModel(vocab_size, embedding_dim)

# model optimizer
optimizer = torch.optim.Adagrad(
    model.parameters(),
    lr=learning_rate
)

# while loop to loop through all the characters and # initialize pointer
epoch = 0
iteration = 0
while epoch < num_epochs:

    p = 0

    while p < len(data) - 1:

        # dynamic shortening of sequences to get left over data
        end = min(p + seq_length, len(data) - 1)

        # 1. Extract Inputs and Targets
        inputs = data[p:end]
        targets = data[p+1:end+1]

        # 2. Forward Pass
        logits = model(inputs) # can also use model.forward(inputs)

        # 3. compute cross-entropy loss
        loss = F.cross_entropy(logits, targets)

        # 4. Clear left-over accumulated gradients
        optimizer.zero_grad()

        # 5. Back-Propagation
        loss.backward()

        # 6. update weights:
        """
        model.embedding.weight
        model.linear.weight
        model.linear.bias

        Even though the running average has no learnable parameters, it participates in back-prop.
        the chain rule mandates we need to back-prop through every operation. The running average contributes the constants
        1/2, 1/3, 1/4 depending upon which term we are differentiating.
        """
        if iteration == 0:
            for name, param in model.named_parameters():
                print(name)
                print(param.shape)
                print(param.grad.shape)
                print()

        optimizer.step()

        # 7. Print loss every 500 iterations
        if (iteration+1)%500 == 0:
            print("Iteration: ", iteration+1, " Loss: ", loss)

        # 8. Advance p and iter
        p += seq_length
        iteration += 1

    epoch += 1

