from pathlib import Path
import torch
import torch.nn as nn
import torch.nn.functional as F
import helpers
from attention import SelfAttention


# 1. What changes between the two models?
# Both start with a character lookup and finish with a vocabulary projection.
# Only the way we combine the characters in between changes.

class AverageLanguageModel(nn.Module):

    def __init__(self, 
                 vocab_size, 
                 embedding_dim, 
                 seq_length=25,
                 use_attention=False,
                 use_positional_embeddings=False):
        
        super().__init__()

        # Initialize shared layers first so both models start with identical weights.
        self.embedding = nn.Embedding(vocab_size, embedding_dim)
        self.linear = nn.Linear(embedding_dim, vocab_size)

        # instantiate only if doing attention:
        # The original two-argument constructor still gives us the running average.
        self.attention = None
        if use_attention:
            self.attention = SelfAttention(embedding_dim)

        # Initialize positions last so both attention runs start with identical Q, K and V.
        self.positional_embedding = None
        if use_positional_embeddings:
            self.positional_embedding = nn.Embedding(seq_length, embedding_dim)
        

    # forward pass expects the indices of the characters according to STOI
    def forward(self, inputs):

        # hence inputs = {in0, in1, in2, in3, and so on}
        # each is an integer: index associated to that character
        # input: (seq_length, )
        # the embedder just stacks the feature vector of the indexes in the input:
        # in this case, it will find the feature vectors of in0, in1 and so on
        # and stack them: so output will be 25*32 matrix which is x
        # Each of the L input IDs selects one row. For 'love', x has shape (4, 32).
        # love has 4 characters and each charactter has one embedding row. 
        token_embeddings = self.embedding(inputs)

        # pass through positional embeddings:
        if self.positional_embedding is None:
            x = token_embeddings
        else:
            T = inputs.shape[0]
            positions = torch.arange(T, device=inputs.device)
            position_embeddings = self.positional_embedding(positions)

            # add both token and position embeddings
            x = token_embeddings + position_embeddings

        if self.attention is None:
            # use running average model
            # At the third position we want (x0 + x1 + x2) / 3.
            # The column [1, 2, ..., L] divides each row by its own prefix length.
            # Causal Running average (to replace old hidden states in RNN)
            # Since x: is 25*32, and 25 represents number of characters
            # 32 means number of features per character
            # we need to average out consecutive characters in the sequence, hence averaging on the row dim
            T = x.shape[0] # T is 25

            # counts becomes [1, 2, 3, 4, ...., 25]    
            counts = torch.arange(1, T+1, device=x.device).view(T, 1)

            # y is the running average vector
            ## y0=x0, y1 = (x0 + x1)/2; y2 = (x0+x1+x2)/3 and so on
            y = torch.cumsum(x, dim=0)/counts

        else:
            # Your SelfAttention handles Q, K, V, scaling and masking internally.
            # It returns one context vector per character, just like the average.
            y = self.attention(x)

        # (L, 32) -> (L, 71). Return raw scores for cross_entropy.
        # propagate contextual representations forward
        # embedding layer + running average brought the characters from the index space to the contextual rep space
        # the linear layer takes it back to vocabulary-sized prediction scores.
        # logits shape: (25*32) * (32*71) = 25*71
        logits = self.linear(y)

        return logits

    # 5. Use the same sampling procedure for every model.
    # add decorator to disable gradient tracking
    @torch.no_grad()
    def generate(self, inputs, max_new_tokens, seq_length):

        for _ in range(max_new_tokens):

            # 1. Extract the most recent seq_length tokens
            """
            We can use any number of characters, not necessarily seq_length. 
            Let's say we have generated 30 characters, and we want to predict the 31st character
            We have two options:
            1. Use the entire history: the running average model can mathematically handle this, there is no constraint. 
            2. Use a sliding window, using only the last 'x' (seq_length) number of characters.

            3. Why sliding window might be better?
            Consider the running average: if we have window of 5 characters:
            - each character gets 20% weight

            If we have 100 characters, each gets 2% 
            Anf if we have 1000 characters, each gets 1%.

            So its a heuristic and a design choice rather than a mathemetical constraint. 
            here, we decide to use seq_length most recent tokens
            """
            # The last T IDs supply context. The sampler still retains all 204 IDs.
            tokens = inputs[-seq_length:]

            # 2. Perform forward pass:
            logits = self(tokens)

            # 3. Extract final row of logits
            """
            As we discussed we use the final row, since it haas the best context among all the rows
            """
            # Only the last row predicts the character after the prompt.
            finalRow = logits[-1]

            # 4. Convert into probabilities:
            probs = torch.softmax(finalRow, dim=-1)

            # 5. Sample one token using torch.multinomial()
            # sample next character: using the probabilities
            next_idx = torch.multinomial(probs, num_samples=1)

            # 6. Append sampled token to inputs:
            inputs = torch.cat((inputs, next_idx), dim=0)

        # 7. return the generated sequence
        return inputs



def train_one_epoch(model, optimizer, data, seq_length, iteration):
    """data holds all training IDs. iteration counts updates across epochs."""
    # 4. One pass through the supplied text, one sequence at a time.
    model.train()
    total_loss = 0.0
    total_predictions = 0

    # while loop to loop through all the characters and # initialize pointer
    # p is the index of the first input character in this sequence.
    p = 0

    while p < len(data) - 1:

        # dynamic shortening of sequences to get left over data
        end = min(p + seq_length, len(data) - 1)

        # 1. Extract Inputs and Targets
        inputs = data[p:end]
        targets = data[p+1:end+1]

        # 2. Forward Pass
        logits = model(inputs) # can also use model.forward(inputs)

        # 3. compute cross-entropy loss
        loss = F.cross_entropy(logits, targets)

        # 4. Clear left-over accumulated gradients
        optimizer.zero_grad()

        # 5. Back-Propagation
        loss.backward()

        # 6. update weights:
        """
        model.embedding.weight
        model.linear.weight
        model.linear.bias

        Even though the running average has no learnable parameters, it participates in back-prop.
        the chain rule mandates we need to back-prop through every operation. The running average contributes the constants
        1/2, 1/3, 1/4 depending upon which term we are differentiating.
        """
        if iteration == 0:
            for name, param in model.named_parameters():
                print(name)
                print(param.shape)
                print(param.grad.shape)
                print()

        optimizer.step()

        # Cross-entropy averages over the current sequence. Multiply by its
        # length so the short final sequence gets the correct weight.
        total_loss += loss.item() * len(targets)
        total_predictions += len(targets)

        # 7. Print loss every 500 iterations
        if (iteration+1)%500 == 0:
            print("Iteration: ", iteration+1, " Loss: ", loss)

        # 8. Advance p and iter
        p += seq_length
        iteration += 1

    return total_loss / total_predictions, iteration


@torch.no_grad()
def validation_loss(model, validation_songs, seq_length):
    """Use fixed weights and start each validation song with fresh context."""
    model.eval()
    total_loss = 0.0
    total_predictions = 0

    for song in validation_songs:
        p = 0
        while p < len(song) - 1:
            # Same one-character shift as training. Never predict across songs.
            end = min(p + seq_length, len(song) - 1)
            inputs = song[p:end]
            targets = song[p+1:end+1]

            logits = model(inputs)
            loss = F.cross_entropy(logits, targets)
            total_loss += loss.item() * len(targets)
            total_predictions += len(targets)
            p = end

    return total_loss / total_predictions


def main():
    # model hyper-parameters
    embedding_dim = 32     # Features representing each character
    seq_length = 25        # Maximum characters per forward pass
    learning_rate = 0.01   # Initial AdaGrad step size
    num_epochs = 20        # Complete passes through the training text
    prompt = "love"        # Identical starting text for all three models
    max_new_tokens = 200   # Number of characters appended to the prompt

    torch.set_num_threads(1)
    rnn_folder = Path(__file__).resolve().parents[1] / "RNNs"
    lyrics_path = rnn_folder / "data" / "lyrics.txt"
    train_ids, validation_songs, stoi, itos, vocab = helpers.prepare_data(lyrics_path)
    vocab_size = len(vocab)

    # Use a disposable model to measure update time before training.
    device = helpers.choose_device(AverageLanguageModel, train_ids, vocab_size,
                                   embedding_dim, seq_length, learning_rate)
    training_data = train_ids.to(device)
    validation_data = []
    for song in validation_songs:
        validation_data.append(song.to(device))

    results = helpers.create_results_folder()
    for model_name in ("average", "attention", "attention_position"):
        print("Training", model_name)
        # Only the third model adds position vectors before causal attention.
        use_attention = model_name in ("attention", "attention_position")
        use_positions = model_name == "attention_position"

        # initialize model:
        # Reset before each build. Benchmark updates never carry over into training.
        torch.manual_seed(42)
        model = AverageLanguageModel(
            vocab_size=vocab_size,
            embedding_dim=embedding_dim,
            seq_length=seq_length,
            use_attention=use_attention,
            use_positional_embeddings=use_positions
        )
        model.to(device)

        # model optimizer
        # Each model gets a fresh optimizer. Keep it across epochs so AdaGrad
        # retains its accumulated squared gradients.
        optimizer = torch.optim.Adagrad(model.parameters(), lr=learning_rate)

        iteration = 0
        for epoch in range(1, num_epochs + 1):
            # Training loss spans successive updates. Validation evaluates one fixed
            # set of weights after all updates for this epoch.
            train_loss, iteration = train_one_epoch(
                model, optimizer, training_data, seq_length, iteration
            )
            val_loss = validation_loss(model, validation_data, seq_length)
            helpers.record_loss(results, model_name, epoch, train_loss, val_loss)

        # Training complete:
        model.eval() # set model to evaluation mode
        model.cpu()
        helpers.save_model(results, model_name, model, vocab, embedding_dim, seq_length)

        # Generate on CPU with the same starting random seed for every model.
        torch.manual_seed(123)
        inputs = helpers.encode(prompt, stoi)
        generated = model.generate(inputs, max_new_tokens, seq_length)
        generated_text = helpers.decode(generated, itos)
        helpers.save_sample(results, model_name, generated_text)

    # The checkpoint has its own training history. Only evaluate it here.
    checkpoint = rnn_folder / "checkpoints" / "lyrics_model.npz"
    rnn_loss, sample = helpers.evaluate_rnn(checkpoint, vocab, validation_songs,
                                            prompt, max_new_tokens)
    helpers.record_loss(results, "RNN", "checkpoint", "", rnn_loss)
    helpers.save_sample(results, "RNN", sample)


if __name__ == "__main__":
    main()
