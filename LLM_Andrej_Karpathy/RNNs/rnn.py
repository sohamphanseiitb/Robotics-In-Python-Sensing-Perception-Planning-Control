# Library Imports
import numpy as np

# 1. Read lyrics.txt into a string
with open("LLM_Andrej_Karpathy\\RNNs\\data\\lyrics.txt") as f:
    lyrics = f.read()

# 2. Extract all the unique characters and sort them
unique_chars = sorted(set(lyrics))

# 3. Calculate dataset size and vocabulary size
vocab_size = len(unique_chars)
dataset_size = len(lyrics)

# 4. Create character to index mapping, and vice versa
char_to_idx = {ch: i for i, ch in enumerate(unique_chars)}
idx_to_char = {i: ch for i, ch in enumerate(unique_chars)}

# let's encode "Hey Jude" into list of integers
heyJudechar2Int = [char_to_idx[ch] for ch in "Hey Jude"]
heyJudeInt2char = "".join(idx_to_char[i] for i in heyJudechar2Int)

# print("Dataset Size: ", dataset_size)
# print("Vocabulary Size: ", vocab_size)
# print("Original Lyrics: Hey Jude")
# print("Lyrics Encoded to Int: ", heyJudeInt)
# print("lyrics decoded back: ", heyJudeChr)


# 5. Implement one-hot encoding
def one_hot_encode(idx, vocab_size):

    a = np.zeros((vocab_size, 1))
    a[idx] = 1
    return a

x = one_hot_encode(char_to_idx['H'], vocab_size)
print(x)
print("Index of H: ", char_to_idx['H'])
print(x.shape)
print(np.sum(x))

# 6. Initialize the RNN
hidden_size = 100
seq_length = 25
learning_rate = 0.1

# 7. Model parameters
Wxh = np.random.randn(hidden_size, vocab_size)*0.01
Whh = np.random.randn(hidden_size, hidden_size)*0.01
Why = np.random.randn(vocab_size, hidden_size)*0.01
bh = np.zeros((hidden_size, 1))
by = np.zeros((vocab_size, 1))

# 8. Initial hidden state
hprev = np.zeros((hidden_size, 1))