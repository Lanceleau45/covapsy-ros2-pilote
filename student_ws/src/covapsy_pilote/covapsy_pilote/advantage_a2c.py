"""
=====================================================================================
  ÉTAPE 2 : APPRENTISSAGE PAR RENFORCEMENT, Advantage Actor-Critic (A2C), en NumPy pur
=====================================================================================

Le clone (étape 1) imite le pilote classique : il ne peut pas faire MIEUX que lui.
L'A2C part de ce clone et l'améliore en essayant de petites variations de commande et
en gardant celles qui rapportent le plus de RÉCOMPENSE (définie dans pilote.py).

Deux réseaux (même MLP que le clone, voir behavioral_cloning.py) :

    ACTEUR   s (360) ──▶ μ (2)   commande « moyenne » (avant tanh), INITIALISÉ AVEC LE CLONE
    CRITIQUE s (360) ──▶ V(s)    « combien de récompense vais-je encore gagner d'ici ? »

À chaque scan (~10 Hz) :
  1. choisir   u = μ(s) + σ·ε   (ε ~ N(0, 1) : exploration)      a = tanh(u)  -> commande
  2. observer  la récompense r et le scan suivant s'
  3. AVANTAGE  δ = r + γ·V(s') − V(s)     (« mieux ou moins bien que prévu ? »)
  4. CRITIQUE  rapprocher V(s) de r + γ·V(s')          perte = ½ δ²
  5. ACTEUR    rendre u plus probable si δ > 0, moins probable si δ < 0
               perte = −δ · log π(u|s)   avec π = gaussienne N(μ, σ²)
               gradient : d(−δ log π)/dμ = −δ (u − μ) / σ²
               (lr_acteur PETIT, 1e-4 : à 1e-3 le clone est oublié et la voiture tape)

γ (gamma, 0 < γ < 1) : importance du futur. σ (sigma) : amplitude de l'exploration.
Pendant les premiers pas (« échauffement »), seul le critique apprend : un critique
encore aléatoire donnerait des avantages absurdes et abîmerait le clone.
=====================================================================================
"""
import os

import numpy as np

from covapsy_pilote.behavioral_cloning import MLP


class ActorCritic:

    def __init__(self, n_entrees=360, n_sorties=2, n_caches=128, poids_clone=None,
                 gamma=0.95, lr_acteur=1e-4, lr_critique=1e-3, sigma=0.1,
                 echauffement=500, graine=0):
        # ACTEUR : on repart du clone si on l'a (sinon : réseau aléatoire, très long à apprendre)
        if poids_clone and os.path.isfile(poids_clone):
            self.acteur = MLP.charger(poids_clone)
        else:
            self.acteur = MLP(n_entrees, n_caches, n_sorties, graine=graine)
        self.critique = MLP(n_entrees, n_caches, 1, graine=graine + 1)
        self.gamma, self.sigma = gamma, sigma
        self.lr_acteur, self.lr_critique = lr_acteur, lr_critique
        self.echauffement = echauffement
        self.n_pas = 0                         # nombre d'appels à learn()
        self.rng = np.random.default_rng(graine)

    # ---------------------------------------------------------------------------------
    def choose_action(self, s, explorer=True):
        """s (1, 360) -> (a, u) : a = tanh(u) dans [-1, 1] (commande normalisée), u brut.

        explorer=False : u = μ(s), la commande la plus probable (le clone au départ).
        """
        mu = self.acteur.forward(s)
        u = mu + self.sigma * self.rng.standard_normal(mu.shape) if explorer else mu
        return np.tanh(u), u

    def valeur(self, s):
        """V(s) : estimation du critique (utile pour l'affichage)."""
        return float(self.critique.forward(s)[0, 0])

    # ---------------------------------------------------------------------------------
    def learn(self, s, a, u, r, s_suivant, done):
        """Un pas d'A2C sur la transition (s, u, r, s'). Renvoie l'avantage δ.

        a (commande normalisée) est gardé dans la signature pour la lisibilité : le
        gradient se calcule sur u, la valeur AVANT tanh (tanh ne dépend pas des poids).
        done=True : s' est terminal (choc), il n'y a pas de futur à ajouter.
        """
        # 3. avantage (TD) : V(s') d'abord, car forward() écrase la mémoire de backward()
        v_suivant = 0.0 if done else float(self.critique.forward(s_suivant)[0, 0])
        cible = r + self.gamma * v_suivant
        v = self.critique.forward(s)
        delta = cible - float(v[0, 0])

        # 4. critique : perte ½ (cible − V(s))²  =>  dPerte/dV = −δ
        self.critique.pas_adam(self.critique.backward(np.array([[-delta]])),
                               lr=self.lr_critique)

        # 5. acteur (après l'échauffement) : perte −δ log π(u|s)
        if self.n_pas >= self.echauffement:
            mu = self.acteur.forward(s)
            dmu = -delta * (u - mu) / self.sigma ** 2
            # SGD et non Adam : Adam normalise le pas, il amplifierait le bruit d'un
            # avantage calculé sur UN seul exemple et ferait vite oublier le clone
            self.acteur.pas_sgd(self.acteur.backward(dmu), lr=self.lr_acteur)
        self.n_pas += 1
        return delta

    # ---------------------------------------------------------------------------------
    def sauver(self, chemin_acteur):
        """Acteur au format du clone (relisible par PiloteClone) + critique à côté."""
        self.acteur.sauver(chemin_acteur)
        self.critique.sauver(chemin_critique(chemin_acteur))

    def charger_critique(self, chemin_acteur):
        """Reprendre un apprentissage : recharge le critique sauvé avec cet acteur."""
        c = chemin_critique(chemin_acteur)
        if os.path.isfile(c):
            self.critique = MLP.charger(c)
            self.n_pas = self.echauffement        # critique déjà entraîné
            return True
        return False


def chemin_critique(chemin_acteur):
    base, ext = os.path.splitext(chemin_acteur)
    return f'{base}_critique{ext or ".npz"}'
