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
        """
        relevance = query @ keys.T

        ## 4.2 Convert logits into probabilities: attention weights
        """
        weights.dim: 4 * 4
        """
        weights = torch.softmax(relevance, dim=-1)

        # verify
        row_sums = weights.sum(dim=-1)

        assert torch.allclose(
            row_sums,
            torch.ones_like(row_sums)
        )

        print(weights.shape)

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

        return out

# trials

torch.manual_seed(42)

x = torch.randn(4, 32)

attention = SelfAttention(32)

scores = attention(x)

print(scores)
print(scores.shape)