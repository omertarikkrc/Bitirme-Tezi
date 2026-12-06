function W=omega(w)
%q_dot = 0.5 * w * q 
% açısal hızı q ile çarğılacak forma sokuyoruz.


W = [ 0  , -w(1)  ,  -w(2)  ,  -w(3);
     w(1),  0     ,   w(3)  ,   -w(2);
     w(2), -w(3)  ,   0     ,   w(1);
     w(3),  w(2)  ,  -w(1)  ,0];
end
