import numpy as np
from helpers import softmax


def initialize_parameters(hidden_size, vocab_size):

    # 7. Model parameters
    Wxh = np.random.randn(hidden_size, vocab_size)*0.01
    Whh = np.random.randn(hidden_size, hidden_size)*0.01
    Why = np.random.randn(vocab_size, hidden_size)*0.01
    bh = np.zeros((hidden_size, 1))
    by = np.zeros((vocab_size, 1))

    return Wxh, Whh, Why, bh, by


## implement the forward pass in a function
def forward_pass(inputs, targets, hprev, Wxh, Whh, Why, bh, by):

    hidden_size, vocab_size = Wxh.shape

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


def backward_pass(inputs, targets, hs, ps, Wxh, Whh, Why, bh, by):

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
    dhnext = np.zeros_like(hs[-1])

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

    return dWxh, dWhh, dWhy, dbh, dby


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


def update_weights(params, gradients, memory, learning_rate):

    Wxh, Whh, Why, bh, by = params
    dWxh, dWhh, dWhy, dbh, dby = gradients
    mWxh, mWhh, mWhy, mbh, mby = memory

    # gradient clipping: solves the exploding gradients problem
    ## out argument makes sure the array is modified in place
    for grad in [dWxh, dWhh, dWhy, dbh, dby]:
        np.clip(grad, -5, 5, out=grad)

    # update weights
    """
    this means in the first turn:
    param: Wxh
    grad: dWxh
    mem: mWxh
    """
    for param, grad, mem in zip([Wxh, Whh, Why, bh, by],
                                [dWxh, dWhh, dWhy, dbh, dby],
                                [mWxh, mWhh, mWhy, mbh, mby]):

        # accumulate squared gradients
        mem += grad**2

        # update parameters
        param -= learning_rate * grad / np.sqrt(mem + 1e-8)
