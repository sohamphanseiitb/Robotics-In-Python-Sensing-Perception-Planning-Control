import torch

def process_data(path_to_lyrics: str):

    with open(path_to_lyrics, encoding="utf-8") as f:
        text = f.read()
        vocab = sorted(set(text))
        vocab_size = len(vocab)

        # create stoi and itos dictionaties: string to integer and integer to string
        stoi = {}
        itos = {}
        for idx, ch in enumerate(vocab):
            stoi[ch] = idx
            itos[idx] = ch

    return text, stoi, itos, vocab, vocab_size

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
