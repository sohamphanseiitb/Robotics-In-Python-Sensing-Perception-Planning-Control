import torch
import torch.nn as nn
import torch.nn.functional as F

"""
Think of the Query, Key, Value like we search for objects in a Python dictionary. 

Consider this:

student = {
    "name": "Soham",
    "subject": "Machine Learning",
    "framework": "PyTorch"
}

When we say student["name"]: python gives out the value: "Soham"
This is a deterministic response. The key determines which data to retrieve/ or where to retrieve data from,
and the value is the actual data. 

Attention is just a generalized, differentiable, approximate lookup.

Instead of just matching one key, we compute how strongly the query matches every available key.
Based on these weights, we retrieve a weighted combination of the "values".

Having Q, K, and V gives us the freedom to learning this fuzzy matching process.

"""

class SelfAttention(nn.Module):

    def __init__(self, embedding_dim):

        # initialize the parent class from which this class is derived from
        super().__init__()

        # 1. Initialize query transformation
        self.Q = nn.Linear(embedding_dim, embedding_dim, bias=False)

        # 2. Initialize key transformation
        self.K = nn.Linear(embedding_dim, embedding_dim, bias=False)

        # 3. Initialize value transformation
        self.V = nn.Linear(embedding_dim, embedding_dim, bias=False)

    def forward(self, x):

        """
        Dimension of x depends on what input is given. 
        If "Soham" is the input: then x.dim: = 5*32
        """

        # 1. Compute Queries

        '''
        x   : numChars * 32
        Q   : 32 * 32
        x@Q^T : numChars * 32 
        '''
        query = self.Q(x)

        # 2. Compute keys

        """
        x   : numChars * 32
        K   : 32 * 32
        x@K^T : numChars * 32
        """
        keys = self.K(x)

        # 3. Compute values
        """
        x   : numChars * 32
        K   : 32 * 32
        x@V^T : numChars * 32
        """
        values = self.V(x)

        # 4. Compute attention scores

        ## 4.1 Determine relevance: attention scores
        """
        query: numChars * 32
        keys: numChars * 32
        query@keys.T = (numChars * 32) @ (32* numChars): numChars * numChars

        Also, divide by sqrt(d_k): where d_k is the embedding dim:

        A single attention score is sum_{i=1}^{d_k} q_i*k_i

        Var(q_i*k_i) = 1
        Var(s) = d_k
        std(s) = sqrt{d_k}

        If relevance values keep increasing: the softmax probabilities are going to keep decreasing.
        Causing flatter gradients, and no meaningful updates to the weights. 

        hence, dividing by the std deviation helps keep them magnitude in check. 
        Just some kinda normalization

        """
        d_k = keys.shape[-1]
        relevance = (query @ keys.T) / (d_k ** 0.5)

        # print("Relevance before masking: ", relevance)

        ### 4.1.1. Implement Causal Masking
        """
        What is Causal Masking?

        In the final attention weights, the first row contains weights for l. 
        Row L, and column O mean: 
            construct a representation for L, 
            looking up for the character O, 
            finding how strongly we weigh 'O's value vector with respect to L. 
        Which means, how much of an effect 'O' has on L. 
        But language is directional. And 'O'comes after L, hence O can have no effect on L.
        Which is why we need to make those attention weights zero. 

        This argument holds up more or less, but language is not directional. 
        It is bi-directional: look at the following examples:

        - I went to the bank to deposit money. 
        - I sat on the bank of the river. 

        The words after bank, help determine its meaning. Hence a model can use future context. 

        However, for our application: we are building an auto-regressive language model,
        where we generate text character by character, and where future characters haven't been generated yet. 

        Which is why we will be enforcing that constraint. 
        Now, how does Causal masking work?

        For "love" the contextual representations (y's) are:

        y_l = w_(l, l)*v_l + w_(l, o)*v_o + w_(l, v)*v_v + w(l, e)*v_e
        and so on for y-o, y_v, y_e

        w = [[w_(l, l)  w_(l, o), w_(l, v), w_(l, e)]
             [w_(o, l), w_(o, o), w_(o, v), w_(o, e)]
             [w_(v, l), w_(v, o), w_(v, v), w_(v, e)]
             [w_(e, l), w_(e, o), w_(e, v), w_(e, e)]
            ]
        
        w := attention weights matrix
        
        We make this a lower triangular matrix (everything above the diagnoal is zero)
        Which is how we enforce causality: and this is causal masking

        Note that in RNN, because the hidden states are generated in sequence, causality is embedded within the architecture. 
        
        """

        T = x.shape[0] # determine sequence length
        mask = torch.tril(torch.ones(T, T, device=x.device)) # create mask

        # print("Mask: ", mask)

        # we are filling -inf here, so in softmax (e^x) makes them zero
        relevance = relevance.masked_fill(mask == 0, float('-inf'))

        # print("Relevance after masking: ", relevance)

        ## 4.2 Convert logits into probabilities: attention weights
        """
        weights.dim: 4 * 4
        """
        weights = torch.softmax(relevance, dim=-1)

        # verify : sum of each row is 1
        row_sums = weights.sum(dim=-1)

        assert torch.allclose(
            row_sums,
            torch.ones_like(row_sums)
        )

        # print(weights)

        ## 4.3 Aggregate information
        """
        values: numChars*32
        weights: numChars*numChars
        scores: numChars*32

        scores represent the contextual representation of all 4 characters. 
        score(i, j) is the weight assigned by token i, to the value of token j. 

        - Row: Which character are we constructing a contextual representation for?
        - Column: Which character are we retrieving information from?
        - Entry: How strongly do we weight that character's value vector?

        """
        out = weights @ values

        # verify: y_l (first character is same as value vector) = v_l, since there's just one weight, and it needs to sum to 1
        assert torch.allclose(out[0], values[0])

        return out

# trials

if __name__ == "__main__":

    torch.manual_seed(42)

    x = torch.randn(4, 32)

    attention = SelfAttention(32)

    scores = attention(x)

    print(scores)
    print(scores.shape)