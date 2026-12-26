"""
This script helps in auto-regressive generation.

1. During training, we supplied the ground truth character at every timestep.
2. During generation, we feed the model's own sampled character back into it.

We just need:
1. Trained weights and biases
2. An initial hidden state
3. A starting character

We don't need ground truth targets, loss calculation, backpropagation or weight updates

"""

from datetime import datetime
from pathlib import Path
import numpy as np
from helpers import softmax


def generate(params, unique_chars, seed_char, num_chars, temperature):

    # 1. Get the weights and biases supplied to us
    Wxh, Whh, Why, bh, by = params

    # 2. Calculate vocabulary size and hidden size
    vocab_size = Wxh.shape[1]
    hidden_size = Whh.shape[0]

    # 3. Create character to index mapping, and vice versa
    char_to_idx = {ch: i for i, ch in enumerate(unique_chars)}
    idx_to_char = {i: ch for i, ch in enumerate(unique_chars)}

    # 4. Check the temperature before we start generating characters
    if temperature <= 0:
        raise ValueError("Temperature must be positive")

    """
    Let's explore the temperature concept:

    We modify the softmax with a new scalar T:

    Instead of the exp term in softmax, e^x, we use e^{x/T}

    Now how does it change things:
    Character	Logit	T = 0.5	    T = 1	    T = 2	    T = 10
    a	        1	    0.21%	    3.21%	    10.15%	    21.38%
    b	        2	    1.58%	    8.71%	    16.74%	    23.63%
    c	        3	    11.71%	    23.69%	    27.60%	    26.12%
    d	        4	    86.50%	    64.39%	    45.51%	    28.87%

    Observe how the probability distribution changes.
    - T<1 — Amplifies differences between logits, making predictions more deterministic.
    - T=1 — Our original softmax.
    - T>1 — Reduces differences between logits, encouraging more randomness.

    """

    # convert seed character to its corresponding index
    current_idx = char_to_idx[seed_char]

    # initialize hidden state
    hprev = np.zeros((hidden_size, 1))

    # create a string to keep appending generated characters
    genChars = ""

    for t in range(num_chars):

        # compute hidden state
        """
        a_t = Wxh*x_t + W_hh*h_{t-1} + bh
        h_t = tanh(a_t)

        however reusing the indexing method rather than matrix multiplications
        """
        ht = np.tanh(Wxh[:, [current_idx]] + Whh @ hprev + bh)

        # update previous hidden state
        hprev = ht

        # compute output logits
        yt = Why @ ht + by

        # compute probabilities using softmax (temperature controlled)
        pt = softmax(yt/temperature)

        # sample the next character index
        # nextIdx = np.argmax(pt) # index with maximum probability
        nextIdx = np.random.choice(vocab_size, p=pt[:, 0])

        # convert index to character and store it
        nextChar = idx_to_char[nextIdx]
        genChars += nextChar

        # update index
        current_idx = nextIdx

    return genChars


if __name__ == "__main__":

    # 1. Load the trained model from checkpoints/
    model_path = Path(__file__).parent / "checkpoints" / "lyrics_model.npz"
    with np.load(model_path) as model:

        # 2. Extract the learned weights and biases
        Wxh = model["Wxh"]
        Whh = model["Whh"]
        Why = model["Why"]
        bh = model["bh"]
        by = model["by"]
        params = Wxh, Whh, Why, bh, by

        # 3. Extract the vocabulary
        unique_chars = model["unique_chars"]

    # 4. Let's generate some lyrics using the trained weights
    seed_char = 'H'
    num_chars = 200
    temperature = 0.8

    genChars = generate(params, unique_chars, seed_char, num_chars, temperature)
    print("Generated String: ", genChars)

    # make sure the generations folder exists
    generations_dir = Path(__file__).parent / "generations"
    generations_dir.mkdir(parents=True, exist_ok=True)

    # save the generated lyrics in a separate file each time we run the script
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    output_file = generations_dir / f"lyrics_T{temperature}_{timestamp}.txt"
    with open(output_file, "x", encoding="utf-8") as f:
        f.write(genChars)

    print("Saved lyrics to:", output_file)
