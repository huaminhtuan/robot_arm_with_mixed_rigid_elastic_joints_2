for i=1:number_of_joint
    if consig(i)>24
        consig(i) = 24;
    elseif consig(i)<-24
        consig(i) = -24;
    end
end