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

        # hence x = {x0, x1, x2, x3, and so on}
        # each is an integer: index associated to that character
        # input: (seq_length, )
        # the embedder just stacks the feature vector of the indexes in the input:
        # in this case, it will find the feature vectors of x0, x1 adn so on
        # and stack them: so output will be 25*32 matrix
        x = self.embedding(inputs)

        # Causal Running average (to replace old hidden states in RNN)
        # T is 32
        T = x.shape[1]

        # counts becomes [1, 2, 3, 4, ...., 32]    
        counts = torch.arange(1, T+1, device=x.device).view(1, T, 1)

        # y is the running average vector
        ## y0=y0, y1 = (y0 + y1)/2; y2 = (y0+y1+y2)/3 and so on
        y = torch.cumsum(x, dim=1)/counts

        # propagate contextual representations forward
        # embedding layer brought the characters from the index space to the contextual rep space
        # the linear layer takes it back to the character index space:
        # logits shape: (25*32) * (32*71) = 25*71
        logits = self.linear(y)

        return logits

lyrics_path = Path(__file__).resolve().parents[1] / "RNNs" / "data" / "lyrics.txt"
text, stoi, itos, vocab, vocab_size = process_data(lyrics_path)
data = torch.tensor([stoi[ch] for ch in text], dtype=torch.long)

embedding_dim = 32 
seq_length = 25
model = AverageLanguageModel(vocab_size, embedding_dim)

# initialize pointer
p = 0
end = p + seq_length
inputs = data[p:end]
targets = data[p+1:end+1]

# generate the logits'
logits = model.forward(inputs) # can also use model(inputs)

# compute loss
loss = F.cross_entropy(logits, targets)

