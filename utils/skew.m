function S = skew(v)
%skew symmetric matris üretir cross product yapmak için kullanacaz.
%tork = r x F 
%skew(r)*F    3x3 * 3x1 = 3x1 

    S = [ 0, -v(3), v(2) ;
          v(3), 0, -v(1) ;
          -v(2), v(1), 0];
end