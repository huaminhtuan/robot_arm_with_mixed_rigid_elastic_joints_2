for i=1:3
    if consig(i)>120
        consig(i) = 120;
    elseif consig(i)<-120
        consig(i) = -120;
    end
end