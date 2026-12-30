# Library Imports
from pathlib import Path
from weakref import ref
import numpy as np
from helpers import one_hot_encode
from generate import generate
from rnn_model import initialize_parameters, forward_pass, backward_pass, gradient_check, update_weights
import matplotlib.pyplot as plt

def prepare_data():

    # 1. Read lyrics.txt into a string
    with open("LLM_Andrej_Karpathy\\RNNs\\data\\lyrics.txt") as f:
        lyrics = f.read()

    # 1.1. Separate the songs using the blank line between them
    songs = lyrics.strip().split("\n\n")

    # 1.2. Let's keep entire songs aside for validation
    train_songs = []
    val_songs = []

    # keep every fifth song for validation, starting with the fourth song
    ## with our current dataset, all the validation characters also occur in the training songs
    for i in range(len(songs)):
        if i % 5 == 3:
            val_songs.append(songs[i])
        else:
            train_songs.append(songs[i])

    # 1.3. Join only the training songs since we use lyrics to update our weights

    lyrics = "\n\n".join(train_songs)
    print(f"Training songs: {len(train_songs)}, Validation songs: {len(val_songs)}")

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
    # print(x)
    # print("Index of H: ", char_to_idx['H'])
    # print(x.shape)
    # print(np.sum(x))

    return lyrics, val_songs, unique_chars, char_to_idx


def validation_loss(val_songs, char_to_idx, params, seq_length):

    # 1. Get the weights and biases after training for this epoch
    Wxh, Whh, Why, bh, by = params

    # 2. Keep track of the loss and the number of predictions across all songs
    total_loss = 0.0
    num_predictions = 0

    # 3. Let's go over one validation song at a time
    for song in val_songs:

        # 3.1. We are starting a new song, hence reset the hidden state and the pointer
        hprev = np.zeros_like(bh)
        p = 0
        song_length = len(song)

        while p < song_length - 1:

            # 3.2. Get the end of this chunk
            ## the last character in the song can only be a target
            end = min(p + seq_length, song_length - 1)

            # 3.3. Just like training, shift the targets by one character
            inputs = [char_to_idx[ch] for ch in song[p:end]]
            targets = [char_to_idx[ch] for ch in song[p+1:end+1]]

            # 3.4. Compute the loss for this chunk
            ## we only need the forward pass here since we don't update the weights during validation
            loss, hs, _, _ = forward_pass(inputs, targets, hprev, Wxh, Whh, Why, bh, by)

            # 3.5. Accumulate the loss and count how many predictions we actually made
            ## the last chunk might have fewer than seq_length targets
            total_loss += loss
            num_predictions += len(targets)

            # 3.6. Carry over the last hidden state for the next chunk of this song
            hprev = hs[len(inputs)-1].copy()
            p = end

    # 4. Calculate the average loss per character across all validation songs
    average_loss = total_loss/num_predictions
    return average_loss


def train(lyrics, val_songs, char_to_idx, hidden_size, seq_length, learning_rate, num_epochs):

    dataset_size = len(lyrics)
    vocab_size = len(char_to_idx)
    # keep the characters in the same order as their indices while generating lyrics
    unique_chars = list(char_to_idx)
    params = initialize_parameters(hidden_size, vocab_size)
    Wxh, Whh, Why, bh, by = params

    # 7.1 Using AdaGrad
    r"""
    Instead of using the Vanilla Gradient Descent, let's use AdaGrad.
    AdaGrad maintains a history of squared gradients for each individual parameter.

    G_t = G_{t-1} + g_t^2

    It adjusts the learning rate based on this

    \theta_{t+1} = \theta_t - \frac{\eta}{\sqrt{G_t + \epsilon}} g_t
    """
    mWxh = np.zeros_like(Wxh)
    mWhh = np.zeros_like(Whh)
    mWhy = np.zeros_like(Why)
    mbh = np.zeros_like(bh)
    mby = np.zeros_like(by)
    memory = mWxh, mWhh, mWhy, mbh, mby

    # 8. Initial hidden state
    hprev = np.zeros((hidden_size, 1))

    # 9. Create training data (sequences/chunks of text)
    p = 0 # pointer

    # training for multiple epochs
    ## also adding EMA loss for better loss tracking
    epoch = 0
    epoch_loss = 0.0
    smooth_loss = np.log(vocab_size)
    alpha = 0.999

    ## add variables to store training and validation loss
    training_loss_history = []
    validation_loss_history = []

    ## best model checkpointing
    best_val_loss = np.inf
    best_epoch = 0 # epoch with the lowest validation loss

    # initialize a variable to track how many weight updates are complete:
    iteration = 0

    ## early stopping
    patience = 10 # how many epochs we wait for a meaningful improvement
    min_delta = 0.001 # minimum drop in validation loss since the last meaningful improvement
    epochs_without_improvement = 0
    ref_val_loss = np.inf

    # we need one more character after each input so that we have something to predict
    ## hence the last character in lyrics can only be a target
    ## we still use the last chunk even if it has fewer than seq_length inputs
    while epoch < num_epochs:

        # end is excluded from lyrics[p:end], so our last input is lyrics[end-1]
        ## its corresponding target is lyrics[end], which can go up to the last character in the file
        end = min(p + seq_length, dataset_size-1)

        # let's get the character indices for this chunk and shift the targets by one character
        inputs = [char_to_idx[ch] for ch in lyrics[p:end]]
        targets = [char_to_idx[ch] for ch in lyrics[p+1:end+1]]

        # make sure we have one target for every input
        assert len(inputs) == len(targets)

        loss, hs, ys, ps = forward_pass(inputs, targets, hprev, Wxh, Whh, Why, bh, by)

        # Aggregated Loss Metrics
        # print("Sequence Loss: ", loss)
        # print("Average loss per character: ", loss/len(inputs))

        # update smoothed loss: s_t = alpha*s_{t-1} + (1-alpha)*L_t
        ## we used loss for this chunk, epoch_loss has loss across all chunks for this epoch
        ## also, divided by number of characters, not using seq_length since last chunk might have fewer characters
        ## using per character loss for better metrics
        smooth_loss = alpha*smooth_loss + (1-alpha)*loss/len(inputs)

        # accumulate epoch loss: total loss across all chunks
        epoch_loss += loss

        # these chunks are next to each other in the lyrics file
        ## hence we use the last hidden state of this chunk as a warm start for the next one
        hprev = hs[len(inputs) - 1].copy()

        gradients = backward_pass(inputs, targets, hs, ps, Wxh, Whh, Why, bh, by)
        dWxh, dWhh, dWhy, dbh, dby = gradients

        # check only the first chunk, before clipping or updating the weights
        # numerical gradient verification
        if p == 0 and epoch == 0:
            for name, param, dparam in [("Wxh", Wxh, dWxh), ("Whh", Whh, dWhh),
                                        ("Why", Why, dWhy), ("bh", bh, dbh), ("by", by, dby)]:
                # hprev has already been updated, hence we use hs[-1]
                print(f"Checking {name}")
                error = gradient_check(param, dparam, inputs, targets, hs[-1], Wxh, Whh, Why, bh, by)
                print(f"{name} passed, max absolute error = {error:.2e}")

        update_weights(params, gradients, memory, learning_rate)
        iteration += 1

        # move pointer to the next chunk
        p += seq_length

        # go to next epoch:
        # check if we have completed an epoch
        if p >= dataset_size - 1:

            # increment epoch
            epoch += 1

            # calculate the average training loss per character
            train_loss = epoch_loss/(dataset_size-1)

            # let's see how well we predict characters in songs we haven't trained on
            val_loss = validation_loss(val_songs, char_to_idx, params, seq_length)

            # save the weights only if the validation loss has improved
            ## we save them right away since the next weight update modifies them in place
            # model checkpointing
            if val_loss < best_val_loss:
                best_val_loss = val_loss
                best_epoch = epoch
                save_model(params, unique_chars)

            # early stopping
            if val_loss <= ref_val_loss - min_delta:
                ref_val_loss = val_loss
                epochs_without_improvement = 0
            else:
                epochs_without_improvement += 1

            # print average loss per character
            print(f"Epoch {epoch}/{num_epochs}, Training loss: {train_loss:.4f}, Validation loss: {val_loss:.4f}")

            # store both losses before we stop so we also plot the last epoch
            training_loss_history.append(train_loss)
            validation_loss_history.append(val_loss)

            if epochs_without_improvement >= patience:
                print(f"Early stopping at epoch {epoch} after {patience} epochs without meaningful improvement.")
                break

            # reset pointer
            p = 0

            # reset hidden state
            hprev = np.zeros((hidden_size, 1))

            # reset epoch loss
            epoch_loss = 0

        # print info:
        if iteration%100==0:
            print("Iteration Number: ", iteration, " Smooth Loss: ", smooth_loss)

        # let's see what the network has learnt after every 1000 weight updates
        if iteration % 1000 == 0:
            seed_char = 'H'
            num_chars = 200
            temperature = 0.8

            # use the current weights, generate() initializes its own hidden state
            genChars = generate(params, unique_chars, seed_char, num_chars, temperature)
            print("Generated String: ", genChars)

    if best_epoch > 0:
        print(f"Best validation loss: {best_val_loss:.4f} at epoch {best_epoch}")

    return params, training_loss_history, validation_loss_history


def save_model(params, unique_chars):

    Wxh, Whh, Why, bh, by = params

    # make sure the checkpoints folder exists
    checkpoint_dir = Path("LLM_Andrej_Karpathy/RNNs/checkpoints")
    checkpoint_dir.mkdir(parents=True, exist_ok=True)

    # save the trained model inside checkpoints/
    model_path = checkpoint_dir / "lyrics_model.npz"
    np.savez(
        model_path,
        Wxh=Wxh,
        Whh=Whh,
        Why=Why,
        bh=bh,
        by=by,
        unique_chars=unique_chars
    )

def plot_learning_curves(train_loss_hist, val_loss_hist):

    # 1. Let's see how many epochs we actually completed
    num_epochs = len(train_loss_hist)
    epochs = range(1, num_epochs + 1)

    # 2. Plot the average loss per character for both sets of songs
    plt.figure(figsize=(9, 5))
    plt.plot(epochs, train_loss_hist, label="Training loss")
    plt.plot(epochs, val_loss_hist, label="Validation loss")

    # 3. Label the axes and display the learning curves
    plt.xlabel("Epoch")
    plt.ylabel("Average cross-entropy loss per character")
    plt.title("Character RNN training and validation loss")
    plt.legend()
    plt.grid(True, alpha=0.3)
    plt.tight_layout()
    plt.show()


if __name__ == "__main__":

    train_lyrics, val_songs, unique_chars, char_to_idx = prepare_data()

    # 6. Initialize the RNN
    hidden_size = 100
    seq_length = 25
    learning_rate = 0.1
    num_epochs = 100

    params, train_loss_hist, val_loss_hist = train(train_lyrics, val_songs, char_to_idx, hidden_size, seq_length, learning_rate, num_epochs)
    plot_learning_curves(train_loss_hist, val_loss_hist)
