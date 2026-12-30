import torch
import torch.nn as nn

# # One scalar hidden state per timestep, with a shared output weight.
# h = torch.tensor([1.0, -2.0, 3.0])
# w = torch.tensor(1.0, requires_grad=True)
# target = torch.tensor([0.0, 1.0, 1.0])

# predictions = w * h ## element wise multiplication
# errors = predictions - target ## vector subtraction
# squared_errors = errors ** 2  ## squared element wise
# loss = squared_errors.sum()   ## sum it all

# print("Predictions:", predictions)
# print("Squared errors:", squared_errors)
# print("Total loss:", loss.item())

# # Autograd computes dL/dw and stores it in w.grad.
# loss.backward()
# print("Autograd gradient:", w.grad.item())

# # Check your chain rule calculation independently of autograd.
# with torch.no_grad():
#     contributions = 2 * errors * h
#     manual_grad = contributions.sum()
#     print("Gradient per timestep:", contributions)
#     print("Manual gradient:", manual_grad.item())
#     torch.testing.assert_close(w.grad, manual_grad)


## Implement Token Embeddings
torch.manual_seed(42)
text = "abacadab"
vocab = sorted(set(text))
vocab_size = len(vocab)
embedding_dim = 3 # number of learnable features you want for each character

# create stoi and itos dictionaties: string to integer and integer to string
stoi = {}
itos = {}
for idx, ch in enumerate(vocab):
    stoi[ch] = idx
    itos[idx] = ch

print(stoi)
print(itos)

textTensor = torch.tensor([stoi[ch] for ch in text], dtype=torch.long)
print("Encoded the text into a torch.long tensor: ", textTensor)

### initialize embeddings
num_embeddings = vocab_size
embedding = nn.Embedding(num_embeddings, embedding_dim)
print(embedding.weight)

# do forward pass
forward = embedding.forward(textTensor)
print(forward)

# create dummy loss
loss = forward.sum()
loss.backward()

print(embedding.weight.grad)

