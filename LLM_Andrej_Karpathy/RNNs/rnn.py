# Library Imports
from turtle import back, forward

import numpy as np
from helpers import one_hot_encode, softmax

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

# let's encode "Hey Jude" into a list of integers and decode it back
heyJudechar2Int = [char_to_idx[ch] for ch in "Hey Jude"]
heyJudeInt2char = "".join(idx_to_char[i] for i in heyJudechar2Int)

# print("Dataset Size: ", dataset_size)
# print("Vocabulary Size: ", vocab_size)
# print("Original Lyrics: Hey Jude")
# print("Lyrics Encoded to Int: ", heyJudechar2Int)
# print("lyrics decoded back: ", heyJudeInt2char)

# 5. Test one-hot encoding for the character H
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

# 9. Create training data (sequences/chunks of text)
p = 0 # pointer

## implement the forward pass in a function
def forward_pass(inputs, targets, hprev, Wxh, Whh, Why, bh, by):

    # initialize hidden states, logits and probabilities
    hs = {} # remember the hidden states for this chunk so we can use them during backpropagation
    ys = {} # logits at each time step
    ps = {} # all the probabilities after softmax

    # at t = 0, hs[t-1] gives us the hidden state we carried over from the previous chunk
    hs[-1] = np.copy(hprev)

    # start from zero and accumulate the loss for this chunk
    loss = 0.0

    for t in range(len(inputs)):
    
        # Compute hidden state
        # use h_t = tanh(W_{xh}*x_t + W_{hh}*h_{t-1} + b_h)
        ## inputs[t] tells us where the 1 would be in x_t, so we can directly pick that column of Wxh
        hs[t] = np.tanh(Wxh[:, [inputs[t]]] + Whh@hs[t-1] + bh)
    
        # Compute output logits
        ## y_t = W_{hy}*h_t + b_y
        ys[t] = Why@hs[t] + by
    
        # verification
        assert hs[t].shape == (hidden_size, 1)
        assert ys[t].shape == (vocab_size, 1)
    
        ps[t] = softmax(ys[t])
    
        # verification
        assert ps[t].shape == (vocab_size, 1)
        assert np.isclose(np.sum(ps[t]), 1.0)
        assert np.all(ps[t] <= 1)
        assert np.all(ps[t] >= 0)
    
        # accumulate cross-entropy loss
        # L_t = -sum_i q_i * ln(p_i)
        # qi is 1 for the correct next character and 0 for all the others
        # p_i is the probability our RNN assigned to character i
        ## essentially, only the term where q_i = 1 remains in the sum
        ## targets[t] already gives us that index, so we pick that row from the only column of ps[t]
        loss += -1*np.log(ps[t][targets[t], 0])

    return loss, hs, ys, ps

# generalized numerical gradient checking for verification
def gradient_check(param, dparam, inputs, targets, hprev, Wxh, Whh, Why, bh, by, num_checks=10):

    epsilon = 1e-5
    rng = np.random.default_rng(42)

    # only the columns corresponding to the characters in this chunk contribute to dWxh
    columns = np.unique(inputs) if param is Wxh else np.arange(param.shape[1])
    indices = rng.choice(param.shape[0] * len(columns), num_checks, replace=False)
    max_error = 0.0

    for index in indices:
        i, col = divmod(int(index), len(columns))
        j = int(columns[col])
        og_weight = param[i, j]

        # change only one weight, keeping the initial hidden state the same for both passes
        try:
            param[i, j] = og_weight + epsilon
            posLoss, _, _, _ = forward_pass(inputs, targets, hprev, Wxh, Whh, Why, bh, by)
            param[i, j] = og_weight - epsilon
            negLoss, _, _, _ = forward_pass(inputs, targets, hprev, Wxh, Whh, Why, bh, by)
        finally:
            param[i, j] = og_weight

        numGrad = (posLoss - negLoss)/(2*epsilon)
        backPropGrad = dparam[i, j]
        max_error = max(max_error, abs(backPropGrad - numGrad))

        # when both gradients are close to zero, even a small difference can give a large relative error
        np.testing.assert_allclose(backPropGrad, numGrad, rtol=1e-5, atol=1e-8,
                                   equal_nan=False, err_msg=f"Gradient mismatch at [{i}, {j}]")

    return max_error

# we need one more character after each input so that we have something to predict
## hence the last character in lyrics can only be a target
## we still use the last chunk even if it has fewer than seq_length inputs
while p < dataset_size-1:

    # end is excluded from lyrics[p:end], so our last input is lyrics[end-1]
    ## its corresponding target is lyrics[end], which can go up to the last character in the file
    end = min(p + seq_length, dataset_size-1)

    # let's get the character indices for this chunk and shift the targets by one character
    inputs = [char_to_idx[ch] for ch in lyrics[p:end]]
    targets = [char_to_idx[ch] for ch in lyrics[p+1:end+1]]

    # make sure we have one target for every input
    assert len(inputs) == len(targets)

    loss, hs, ys, ps = forward_pass(inputs, 
                                    targets, 
                                    hprev, 
                                    Wxh, 
                                    Whh, 
                                    Why, 
                                    bh, 
                                    by)

    # Aggregated Loss Metrics
    print("Sequence Loss: ", loss)
    print("Average loss per character: ", loss/len(inputs))

    # these chunks are next to each other in the lyrics file
    ## hence we use the last hidden state of this chunk as a warm start for the next one
    hprev = hs[len(inputs) - 1].copy()

    # backpropagation through time
    ## Initialize gradient accumulators
    dWxh = np.zeros_like(Wxh)
    dWhh = np.zeros_like(Whh)
    dWhy = np.zeros_like(Why)
    dbh = np.zeros_like(bh)
    dby = np.zeros_like(by)

    ## Back-propagation in RNN is a bit different than usual dense NNs
    ## Consider any hidden state ht: it has affected loss Lt, as well as affected losses Lt1, Lt+2 
    ## through ht+1, and ht+2; this indirect effect needs to be accounted for. 
    ## since we are starting at the last character (time-step), there are no more gradients flowing from the future
    ## hence initialize withe zeros
    dhnext = np.zeros_like(hprev)

    # reversed loop for back-prop
    for t in reversed(range(len(inputs))):

        # 1. compute dy
        """
        Loss = -log(p_{t, k}) 
        We get p_t which is a probability vector, which is of size (vocab_size, 1)
        While calculating the loss, we only look at the probability assigned to
        the ground truth character. However, this probability is dependent on
        all the logits because of the denominator in softmax.
        Let's say according to ground truth, the character index is k. 
        Hence we find out how much probability we assigned to that: p[t, k], and then take -log()

        Now, when we differentiate loss with respect to the output logits, we get the following expression
        Remember, logits is also a (vocab_size, 1) array, and j is the running index
        dL/dy_j = p_j  ..... if k != j, if the running index is not equal to ground truth character index
        dL/dy_j = p_j - 1 ..... if  k == j, if the running index is equal to ground truth character index
        """
        dy = ps[t].copy()
        dy[targets[t], 0] -= 1

        # 2. Accumulate dWhy and dby
        # use chain rule on y = W_{hy}*h + b_y
        """
        dL/dWhy = dL/dy * dy/dWhy = dL/dy * h_t^T
        dL/dby = dL/dy * dy/dby = dL/dy
        """
        dWhy += dy @ hs[t].T
        dby += dy

        # 3. Compute dh
        """
        Consider our sequence length is 3. We will forward pass on 3 training samples (pred next char -> GT next char)
        Hence our total loss becomes: L0 + L1 + L2

        now, thanks to the structure of RNNs, h2 affects L2, h1 affects both L1, and L2
        h0 affects all L0, L1, and L2. 

        Now, in our t in reversed(range(len(inputs))): t starts with 2:
        at t = 2, we are computing dL2/dh2
        here there are no future losses: hence dhnext = 0
        Hence:

        dh = Why.T @ dy + dhnext

        Next, lets go to t = 1:
        Here we are computing dL/dh1, but h1 also affects future losses:
        hence, dL/dh1 = dL0/dh1 + dL1/dh1 + dL2/dh1 = 0 + dL1/dh1 + dL2/dh1

        hence dL/dh1 = dh = dL1/dh1 + dL2/dh1
                          = Why.T @ dy + dhnext
        
        Noww, lets' go to t = 0
        We are computing dL/dh0 = dL0/dh0 + dL1/dh0 + dL2/dh0
        here h0 affects L1 and L2: hence dhnext becomes: dhnext = d(L1+L2)/dh0
        and, 

        dL/dh0 = Why.T @ dy + dhnext
        
        """
        dh = Why.T @ dy + dhnext

        # 4. Compute da (back-prop through tanh)
        """
        Let's look at how we compute dhnext:

        at t = 2; dhnext = 0
        at t = 1; dhnext = dL2/dh1
        at t = 0; dhnext = d(L1+L2)/dh0

        for simplicity, lets compute dhnext at t = 1
        dhnext = dL2/dh1
               = dL2/dh2 * dh2/dh1 
               = dh * dh2/dh1

        Now, 
        h2 = tanh(Wxh*x2 + Whh*h1 + b_h)
        dh2/dh1 = d(tanh(Wxh*x2 + Whh*h1 + b_h)) * Whh

        Let's introduce a = Wxh*x2 + Whh*h1 + b_h for simplicity
        hence, h2 = tanh(a2)
        Hence, 

        dL2/dh1 = dL2/dh2 * dh2/da2 * da2/dh1
                = dh      * (1 - tanh^2(a)) * Whh
                = Whh.T @ (dh      * (1 - h2^2))
        """
        da = dh * (1 - hs[t]**2)

        # 5. Accumulate dWxh, dWhh and dbh
        """
        Now, we have, a_t = Wxh*xt + Whh*h_{t-1} + bh

        dL/dWxh = dL/da * xt = da * xt.T
        dL/dWhh = dL/da * h_{t-1} = da * h_{t-1}.T
        dL/dbh = dL/da * 1 = da

        Line 1:
        We have da:: 100*1
        and x_t.T:: 1*45

        However we don't have x_t constructed: but we know that x_t is a one-hot vector
        So whichever index is 1 in x_t, multiplying da with x_t will just choose that index column in da
        and the resulting matrix will be all zeros, but that column

        Hence, instead of doing the matrix multiplication, let's just add intelligently
        """
        dWxh[:, [inputs[t]]] += da
        dWhh += da @ hs[t-1].T
        dbh  += da

        # 6. Compute dhnext
        dhnext = Whh.T @ da


    # check only the first chunk, before clipping or updating the weights
    if p == 0:
        for name, param, dparam in [("Wxh", Wxh, dWxh), ("Whh", Whh, dWhh),
                                    ("Why", Why, dWhy), ("bh", bh, dbh), ("by", by, dby)]:
            # hprev has already been updated, hence we use hs[-1]
            print(f"Checking {name}")
            error = gradient_check(param, dparam, inputs, targets, hs[-1], Wxh, Whh, Why, bh, by)
            print(f"{name} passed, max absolute error = {error:.2e}")


    # gradient clipping

    # update weights

    p += seq_length
