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

    # add decorator to disable gradient tracking
    @torch.no_grad()
    def generate(self, inputs, max_new_tokens, seq_length):

        for _ in range(max_new_tokens):

            # 1. Extract the most recent seq_length tokens
            """
            We can use any number of characters, not necessarily seq_length. 
            Let's say we have generated 30 characters, and we want to predict the 31st character
            We have two options:
            1. Use the entire history: the running average model can mathematically handle this, there is no constraint. 
            2. Use a sliding window, using only the last 'x' (seq_length) number of characters.

            3. Why sliding window might be better?
            Consider the running average: if we have window of 5 characters:
            - each character gets 20% weight

            If we have 100 characters, each gets 2% 
            Anf if we have 1000 characters, each gets 1%.

            So its a heuristic and a design choice rather than a mathemetical constraint. 
            here, we decide to use seq_length most recent tokens
            """
            tokens = inputs[-seq_length:]

            # 2. Perform forward pass:
            logits = self.forward(tokens)

            # 3. Extract final row of logits
            """
            As we discussed we use the final row, since it haas the best context among all the rows
            """
            finalRow = logits[-1]

            # 4. Convert into probabilities:
            probs = torch.softmax(finalRow, dim=-1)

            # 5. Sample one token using torch.multinomial()
            # sample next character: using the probabilities
            next_idx = torch.multinomial(probs, num_samples=1)

            # 6. Append sampled token to inputs:
            inputs = torch.cat((inputs, next_idx), dim=0)

        # 7. return the generated sequence
        return inputs

lyrics_path = Path(__file__).resolve().parents[1] / "RNNs" / "data" / "lyrics.txt"
text, stoi, itos, vocab, vocab_size = process_data(lyrics_path)
data = torch.tensor([stoi[ch] for ch in text], dtype=torch.long)

# model hyper-parameters
embedding_dim = 32 
seq_length = 25
learning_rate = 0.01
num_epochs = 4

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

# Training complete:
model.eval() # set model to evaluation mode

prompt = "love"

inputs = torch.tensor(
    [stoi[ch] for ch in prompt],
    dtype=torch.long
)

generated = model.generate(inputs, 200, seq_length)

generated_text = ''.join(itos[i.item()] for i in generated)

print(generated_text)