import numpy as np


"""
This module contains the function compute derivative.

Time line

   tq     dtp       tp     dtc       tc
---|----------------|----------------|------->


"""

def e_c(dt_c, dt_p, discretisation_scheme_order=2):
    """
    This function computes the e_c coefficient of the derivative scheme.
    
    :param dt_c: Delta t between phi_c and phi_p
    :type dt_c: float
    
    :param dt_p: Delta t between phi_p and phi_q. default=dt_c
    :type dt_p: float
    
    :return: e_c
    :rtype: float
    """
    if discretisation_scheme_order == 2:
        ec = (2 * dt_c + dt_p) / (dt_c * (dt_p + dt_c))
    elif discretisation_scheme_order == 1:
        ec = 1 / dt_c
    else:
        raise ValueError("Discretization scheme order should be either 1  or 2, you tried to use {0}".format(
            discretisation_scheme_order))
    return ec


def e_p(dt_c, dt_p, discretisation_scheme_order=2):
    """
    This function computes the e_q coefficient of the derivative scheme.
    
    :param dt_c: Delta t between phi_c and phi_p
    :type dt_c: float
    
    :param dt_p: Delta t between phi_p and phi_q. default=dt_c
    :type dt_p: float
    
    :return: e_p
    :rtype: float
    """
    if discretisation_scheme_order == 2:
        ep = -(dt_c + dt_p) / (dt_c * dt_p)

    elif discretisation_scheme_order == 1:
        ep = -1 / dt_c
    else:
        raise ValueError("Discretization scheme order should be either 1  or 2, you tried to use {0}".format(
            discretisation_scheme_order))

    return ep


def e_q(dt_c, dt_p, discretisation_scheme_order=2):
    """
    This function computes the e_q coefficient of the derivative scheme.
    
    :param dt_c: Delta t between phi_c and phi_p
    :type dt_c: float
    
    :param dt_p: Delta t between phi_p and phi_q. default=dt_c
    :type dt_p: float
    
    :return: e_q
    :rtype: float
    """
    if discretisation_scheme_order == 2:
        eq = dt_c / (dt_p * (dt_c + dt_p))

    elif discretisation_scheme_order == 1:
        eq = 0
    else:
        raise ValueError("Discretization scheme order should be either 1  or 2, you tried to use {0}".format(
            discretisation_scheme_order))
    return eq


def compute_derivative(phi_c, phi_p, dt_c, phi_q=None, dt_p=None, order=2):
    """
    This function computes the derivative of the function phi using first or second order explicit scheme.

    :param phi_c: [SI] Value of phi at t
    :type phi_c: Union[float, tuple, list, numpy.ndarray]
    :param phi_p: [SI] Value of phi at t-1
    :type phi_p: Union[float, tuple, list, numpy.ndarray]
    :param dt_c: Delta t between phi_c and phi_p
    :type dt_c: float
    :param phi_q: [SI] Value of phi at t-2. default=0
    :type phi_q: Union[float, tuple, list, numpy.ndarray]
    :param dt_p: Delta t between phi_p and phi_q. default=dt_c
    :type dt_p: float
    :param order: Order of discretization scheme (1 or 2)
    :type order: int
    
    :return: Value of derivative at t
    :rtype: Union[float, list]
    """
    try:
        phi_c = np.asarray(phi_c)
        phi_p = np.asarray(phi_p)
        if phi_q is not None:
            phi_q = np.asarray(phi_q)
    except TypeError:
        raise TypeError('Invalid type for value of function for which to compute the derivative. Please input three '
                        'scalars or three arrays (tuple, list, numpy arrays) for phi_c, ĥi_p and phi_q')

    if phi_q is None:
        phi_q = np.zeros(phi_c.shape)

    if not (phi_c.shape == phi_p.shape and phi_p.shape == phi_q.shape):
        raise ValueError('Phi_p, phi_q and phi_c must be of same dimension')

    if order == 1:
        derivative = (phi_c - phi_p) / dt_c

    elif order == 2:
        if dt_p is None:
            dt_p = dt_c
        e_c = (2 * dt_c + dt_p) / (dt_c * (dt_p + dt_c))
        e_p = -(dt_c + dt_p) / (dt_c * dt_p)
        e_q = dt_c / (dt_p * (dt_c + dt_p))
        derivative = e_c * phi_c + e_p * phi_p + e_q * phi_q
    else:
        raise ValueError('Order has to be 1 or 2')
    if derivative.shape == ():
        derivative = float(derivative)
    else:
        derivative = list(derivative)
    return derivative
