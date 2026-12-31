import csv
from datetime import datetime
from pathlib import Path
from time import perf_counter

import numpy as np
import torch
import torch.nn.functional as F

def process_data(path_to_lyrics: str):

    with open(path_to_lyrics, encoding="utf-8") as f:
        text = f.read()
    stoi, itos, vocab, vocab_size = build_vocabulary(text)
    return text, stoi, itos, vocab, vocab_size


def build_vocabulary(text):
    """Both the original process_data and the comparison use the same ID order."""
    vocab = sorted(set(text))
    vocab_size = len(vocab)

    # create stoi and itos dictionaties: string to integer and integer to string
    stoi = {}
    itos = {}
    for idx, ch in enumerate(vocab):
        stoi[ch] = idx
        itos[idx] = ch

    return stoi, itos, vocab, vocab_size

def get_batch(data, numSamples, charsPerSample):

    # generate `numSamples` random indices between [0, len(data)-charPerSample]
    starts = torch.randint(len(data) - charsPerSample, (numSamples,))
    x, y = [], []

    # for every index in starts
    for start_idx in starts.tolist():

        # we already have start index, find the end index: start + charsPerSample
        end = start_idx + charsPerSample

        # create the inputs and targets
        x.append(data[start_idx:end])
        y.append(data[start_idx + 1:end + 1])

    # torch.stack() joins a sequence of tensors along a brand new dimension
    ## increasing the rank of the resulting tensor by 1
    return torch.stack(x), torch.stack(y)


def encode(text, stoi):
    # Each ID indexes one row in the embedding table.
    return torch.tensor([stoi[ch] for ch in text], dtype=torch.long)


def decode(ids, itos):
    return ''.join(itos[index] for index in ids.tolist())


# 2. Keep the validation text out of both training loops.
def prepare_data(lyrics_path):
    # Same blank-line split as RNNs/rnn.py
    text = lyrics_path.read_text(encoding="utf-8")
    songs = text.strip().split("\n\n")
    training_songs = []
    validation_songs = []

    # With zero-based indexing, songs 3, 8, 13, ... go to validation.
    # Join the rest for training and build the vocabulary from that text alone.
    for index, song in enumerate(songs):
        if index % 5 == 3:
            if len(song) > 1:
                validation_songs.append(song)
        else:
            training_songs.append(song)

    training_text = "\n\n".join(training_songs)
    stoi, itos, vocab, vocab_size = build_vocabulary(training_text)
    validation_ids = []
    for song in validation_songs:
        validation_ids.append(encode(song, stoi))
    return encode(training_text, stoi), validation_ids, stoi, itos, vocab


def choose_device(model_class, data, vocab_size, embedding_dim, seq_length, learning_rate):
    # Benchmark single-sequence attention on each available device.
    # Use the faster device for both runs. Larger batches may change the result.
    if not torch.cuda.is_available() or len(data) < 220 * seq_length + 1:
        return "cpu"

    times = {}
    for device in ("cpu", "cuda"):
        torch.manual_seed(42)
        model = model_class(vocab_size, embedding_dim, seq_length=seq_length, use_attention=True).to(device)
        optimizer = torch.optim.Adagrad(model.parameters(), lr=learning_rate)
        ids = data.to(device)

        # Warm up for 20 updates, then time 200. CUDA work can finish after
        # Python returns, so wait for it at both ends of the timing interval.
        for step in range(220):
            if step == 20:
                if device == "cuda":
                    torch.cuda.synchronize()
                start = perf_counter()

            p = step * seq_length
            end = p + seq_length
            logits = model(ids[p:end])
            loss = F.cross_entropy(logits, ids[p+1:end+1])
            optimizer.zero_grad()
            loss.backward()
            optimizer.step()

        if device == "cuda":
            torch.cuda.synchronize()
        times[device] = (perf_counter() - start) / 200
        print(device, "seconds per update", times[device])

    return min(times, key=times.get)


def create_results_folder():
    # 7. Run the comparison and save each run in a separate directory.
    timestamp = datetime.now().strftime("%Y%m%d-%H%M%S-%f")
    folder = Path(__file__).resolve().parent / "comparisons" / timestamp
    folder.mkdir(parents=True)
    print("Saving results to", folder)
    record_loss(folder, "model", "epoch", "train", "validation")
    return folder


def record_loss(folder, model_name, epoch, train_loss, val_loss):
    print(model_name, epoch, train_loss, val_loss)
    with (folder / "loss.csv").open("a", newline="") as file:
        csv.writer(file).writerow([model_name, epoch, train_loss, val_loss])


def save_model(folder, model_name, model, vocab, embedding_dim, seq_length):
    # Save final weights and the ID mapping together for generation.
    # Resuming AdaGrad exactly would also require the optimizer state.
    checkpoint = {
        "state": model.state_dict(),
        "vocab": vocab,
        "dim": embedding_dim,
        "context": seq_length,
        # Record which layers to reconstruct when loading this checkpoint.
        "use_attention": model.attention is not None,
        "use_positional_embeddings": model.positional_embedding is not None,
    }
    torch.save(checkpoint, folder / (model_name + ".pt"))


def save_sample(folder, model_name, text):
    print(model_name, text)
    with (folder / "samples.txt").open("a", encoding="utf-8") as file:
        file.write(model_name + "\n" + text + "\n\n")

    
# 6. Reuse your trained NumPy weights. No RNN training happens here.
# The RNN has its own training history, so it serves as a reference.
@torch.no_grad()
def evaluate_rnn(checkpoint, vocab, validation_songs, prompt, max_new_tokens):
    with np.load(checkpoint) as saved:
        characters = list(saved["unique_chars"])
        # Match the names in rnn_model.py. Wxh maps input to hidden,
        # Whh carries history and Why maps hidden state to output scores.
        Wxh = torch.from_numpy(saved["Wxh"])
        Whh = torch.from_numpy(saved["Whh"])
        Why = torch.from_numpy(saved["Why"])
        bh = torch.from_numpy(saved["bh"]).flatten()
        by = torch.from_numpy(saved["by"]).flatten()

    # Reorder both vocabulary axes to the common ID mapping.
    if set(characters) != set(vocab):
        raise ValueError("The checkpoint and training vocabulary differ.")
    order = [characters.index(ch) for ch in vocab]
    input_vectors = Wxh[:, order].T

    def predict(ids):
        # Start from zero once per supplied sequence. During validation this is a
        # whole song. During generation we replay the full prefix on each call.
        hidden = torch.zeros_like(bh)
        states = []
        # Each x is the column of Wxh for one character, just as in your NumPy RNN.
        for x in input_vectors[ids]:
            hidden = torch.tanh(x + Whh @ hidden + bh)
            states.append(hidden)
        logits = torch.stack(states) @ Why.T + by
        return logits[:, order]

    total_loss = 0.0
    total_predictions = 0
    for song in validation_songs:
        logits = predict(song[:-1])
        targets = song[1:]
        total_loss += F.cross_entropy(logits, targets, reduction="sum").item()
        total_predictions += len(targets)

    torch.manual_seed(123)
    ids = torch.tensor([vocab.index(ch) for ch in prompt])
    for step in range(max_new_tokens):
        probabilities = predict(ids)[-1].softmax(dim=-1)
        next_id = torch.multinomial(probabilities, 1)
        ids = torch.cat((ids, next_id))
    return total_loss / total_predictions, decode(ids, vocab)
