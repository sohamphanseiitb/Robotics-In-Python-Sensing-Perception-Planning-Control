# This file contains useful helper functions
import numpy as np

def one_hot_encode(idx, vocab_size):

    a = np.zeros((vocab_size, 1))
    a[idx] = 1
    return a

def softmax(logits):

    # using softmax(y) = softmax(y-c) for any scalar c
    logits = logits - np.max(logits)

    # compute exponentials
    expLogits = np.exp(logits)

    # normalize
    probabilities = expLogits/np.sum(expLogits)

    # return probabilities
    return probabilities